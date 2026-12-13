"""Estimate longitudinal static balance with a level base in the exported scene."""

import argparse
import json
import math
from pathlib import Path
import stat
import subprocess
from tempfile import NamedTemporaryFile

import mujoco
import numpy as np
from scipy.optimize import brentq
import yaml

from .initial_pose import set_linkage_positions
from .kinematics import WHEEL_JOINTS, offset_joint_positions


def estimate_level_balance(scene):
    """Find a nearby reachable offset at neutral height, without stepping physics."""
    model = mujoco.MjModel.from_xml_path(str(scene))
    base = int(model.joint("base_freejoint").bodyid[0])
    wheels = [model.joint(name).id for name in WHEEL_JOINTS]

    def measure(offset):
        data = mujoco.MjData(model)
        set_linkage_positions(model, data, offset_joint_positions(float(offset)))
        mujoco.mj_forward(model, data)
        left, right = data.xanchor[wheels]
        axle = (left + right) / 2
        axis = (right - left)[:2]
        width = np.linalg.norm(axis)
        if not math.isfinite(width) or width <= 0.0:
            raise ValueError("wheel centers do not define a horizontal axle")
        # Signed horizontal distance orthogonal to the projected axle, positive toward world +X.
        forward = np.array([axis[1], -axis[0]]) / width
        if forward[0] < 0:
            forward = -forward
        return {
            "offset_m": float(offset),
            "com_from_axle_m": float((data.subtree_com[base] - axle)[:2] @ forward),
            "base_x_from_axle_m": float(data.xpos[base, 0] - axle[0]),
        }

    neutral = measure(0.0)
    candidate = neutral if abs(neutral["com_from_axle_m"]) < 1e-6 else None
    # Search within the current balance core's +/-30 mm offset range. Only search
    # the reachable interval connected to neutral on each side.
    for sign in (-1, 1) if candidate is None else ():
        previous = neutral
        for step in range(1, 31):
            try:
                current = measure(sign * step / 1000)
            except subprocess.CalledProcessError as error:
                if error.returncode != 1:
                    raise
                break
            if previous["com_from_axle_m"] * current["com_from_axle_m"] <= 0:
                bracket = sorted((previous["offset_m"], current["offset_m"]))
                root = brentq(lambda offset: measure(offset)["com_from_axle_m"], *bracket,
                              xtol=1e-7)
                result = measure(root)
                if candidate is None or abs(root) < abs(candidate["offset_m"]):
                    candidate = result
                break
            previous = current
    return {"scene": str(scene), "neutral": neutral, "candidate": candidate}


OFFSET_KEY = "balance_offset_m"


def mapping_value(mapping, name):
    values = [value for key, value in mapping.value if key.value == name]
    if len(values) > 1:
        raise ValueError(f"duplicate YAML key: {name}")
    return values[0] if values else None


def updated_profile(text, offset):
    """Change just the offset, keeping other values, comments, and formatting."""
    document = yaml.safe_load(text)
    if not isinstance(document, dict) or not isinstance(document.get("parameters"), dict):
        raise ValueError("profile must contain a 'parameters' mapping")
    if "simulation" in document:
        raise ValueError("move simulation.balance_offset_m to parameters.balance_offset_m first")
    params = document["parameters"]
    old = params.get(OFFSET_KEY)
    if OFFSET_KEY in params and (type(old) not in (int, float) or abs(old) > 0.03
                                 or not math.isfinite(old)):
        raise ValueError(f"profile {OFFSET_KEY} must be finite and within +/-0.03 m")
    if not math.isfinite(offset) or abs(offset) > 0.03:
        raise ValueError("calculated offset is outside +/-0.03 m")
    scalar = yaml.safe_dump(float(offset)).splitlines()[0]

    node = mapping_value(yaml.compose(text, Loader=yaml.SafeLoader), "parameters")
    if not isinstance(node, yaml.MappingNode):
        raise ValueError("profile must contain an explicit 'parameters' mapping")
    existing = mapping_value(node, OFFSET_KEY)
    if existing is not None:
        start, end = existing.start_mark.index, existing.end_mark.index
        updated = text if old == offset else text[:start] + scalar + text[end:]
    elif node.flow_style:
        start = text.index("{", node.start_mark.index, node.end_mark.index) + 1
        suffix = ", " if node.value else ""
        updated = text[:start] + f"{OFFSET_KEY}: {scalar}{suffix}" + text[start:]
    else:
        first_key = node.value[0][0].start_mark
        start = first_key.index
        newline = "\r\n" if "\r\n" in text else "\n"
        entry = f"{OFFSET_KEY}: {scalar}" + newline + " " * first_key.column
        updated = text[:start] + entry + text[start:]

    expected = dict(document, parameters=dict(params, balance_offset_m=offset))
    if yaml.safe_load(updated) != expected:
        raise ValueError("cannot update the offset without changing other YAML values")
    return old, updated


def replace_profile(path, original, updated):
    """Atomically replace a profile, retaining its permission bits."""
    if original == updated:
        return
    temp = None
    try:
        with NamedTemporaryFile(dir=path.parent, delete=False) as handle:
            temp = Path(handle.name)
            handle.write(updated.encode("utf-8"))
        temp.chmod(stat.S_IMODE(path.stat().st_mode))
        if path.read_bytes() != original.encode("utf-8"):
            raise ValueError("profile changed during calculation; rerun the command")
        temp.replace(path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, help="MJCF scene (default: installed robot scene)")
    parser.add_argument("--profile", type=Path, help="existing tuning YAML to compare or update")
    parser.add_argument("--write", action="store_true", help="apply the offset to --profile")
    args = parser.parse_args(argv)
    if args.write and args.profile is None:
        parser.error("--write requires --profile")
    try:
        scene = args.scene
        if scene is None:
            from ament_index_python.packages import get_package_share_directory

            scene = Path(get_package_share_directory("cyberbot_description")) / "mjcf/scene.xml"
        report = estimate_level_balance(scene)
        candidate = report["candidate"]
        if candidate is None:
            print(json.dumps(report, indent=2))
            parser.exit(1, "No reachable level balance offset found; profile unchanged.\n")
        if args.profile is not None:
            path = args.profile.resolve(strict=True)
            original = path.read_bytes().decode("utf-8")
            offset = candidate["offset_m"]
            old, updated = updated_profile(original, offset)
            if args.write:
                replace_profile(path, original, updated)
            report["profile"] = {
                "path": str(path), "previous_offset_m": old, "calculated_offset_m": offset,
                "updated": args.write and original != updated,
            }
    except (OSError, ValueError, LookupError, yaml.YAMLError, subprocess.SubprocessError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
