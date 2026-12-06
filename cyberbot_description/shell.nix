{ pkgs ? import (builtins.fetchTarball {
  url = "https://github.com/NixOS/nixpkgs/archive/e72e4f299401a3689d4b3d5fc6496b11db7064eb.tar.gz";
  sha256 = "1nswjajlz49f219vav8kndzvz5w0549f73ip4fprm65ywflk5yzi";
}) { } }:

pkgs.mkShell {
  packages = [
    pkgs.python3
    pkgs.python3Packages.virtualenv
    pkgs.python3Packages.setuptools
    pkgs.python3Packages.uv-build
    pkgs.stdenv.cc.cc.lib
  ];

  shellHook = ''
    export LD_LIBRARY_PATH="${pkgs.lib.makeLibraryPath [ pkgs.stdenv.cc.cc.lib ]}''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export ONSHAPE_VENV="''${XDG_CACHE_HOME:-$HOME/.cache}/cyberbot-onshape-venv-nix"
    if [ ! -x "$ONSHAPE_VENV/bin/onshape-to-robot" ]; then
      ${pkgs.python3Packages.virtualenv}/bin/virtualenv --system-site-packages "$ONSHAPE_VENV"
      "$ONSHAPE_VENV/bin/pip" install --no-build-isolation onshape-to-robot
    fi
    source "$ONSHAPE_VENV/bin/activate"
    echo "onshape-to-robot: $(command -v onshape-to-robot)"
    echo "Run: source ./export.sh && onshape-to-robot sdf"
  '';
}
