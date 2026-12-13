"""Joint names and the native shared-core neutral-pose helper."""

import json
import os
from pathlib import Path
import shutil
import subprocess


ACTIVE_JOINTS = (
    "joint_left_front", "joint_left_rear", "joint_right_front", "joint_right_rear",
)
PASSIVE_JOINTS = (
    "passive_left_front", "passive_left_rear", "passive_right_front", "passive_right_rear",
)
WHEEL_JOINTS = ("wheel_left", "wheel_right")
JOINT_NAMES = ACTIVE_JOINTS + PASSIVE_JOINTS + WHEEL_JOINTS


def neutral_joint_positions():
    """Return neutral model angles from the C core, not from Python kinematics."""
    return _model_joint_positions()


def offset_joint_positions(offset_m):
    """Return model angles for equal leg heights and a shared fore/aft offset."""
    return _model_joint_positions("--offset-m", str(offset_m))


def _model_joint_positions(*args):
    helper = (os.environ.get("CYBERBOT_MODEL_KINEMATICS")
              or shutil.which("cyberbot_model_kinematics") or shutil.which("model_kinematics"))
    if not helper:
        from ament_index_python.packages import get_package_prefix
        try:
            candidate = Path(get_package_prefix("cyberbot_mujoco")) / "lib/cyberbot_mujoco/model_kinematics"
            if candidate.is_file():
                helper = str(candidate)
        except LookupError:
            pass
    if not helper:
        raise RuntimeError("Shared-core model_kinematics helper not found; build/install it or set "
                           "CYBERBOT_MODEL_KINEMATICS to its executable path")
    return json.loads(subprocess.run([helper, *args], check=True, capture_output=True,
                                    text=True, timeout=10).stdout)
