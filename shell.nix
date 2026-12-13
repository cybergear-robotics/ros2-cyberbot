{
  # Nixpkgs matches the ROS overlay's flake.lock.
  pkgs ? import (builtins.fetchTarball {
    url = "https://github.com/NixOS/nixpkgs/archive/e72e4f299401a3689d4b3d5fc6496b11db7064eb.tar.gz";
    sha256 = "1nswjajlz49f219vav8kndzvz5w0549f73ip4fprm65ywflk5yzi";
  }) {
    overlays = [
      (import "${
        builtins.fetchTarball {
          url = "https://github.com/lopsided98/nix-ros-overlay/archive/814d97b0b7236c0834fc079effa55acabb269926.tar.gz";
          sha256 = "0qfnfakmirws49bj5z6j6jqj7xc3faawdgjdl7wpyp81qqhi9q3k";
        }
      }/overlay.nix")
    ];
  },
}:

let
  ros = pkgs.rosPackages.jazzy;

  # etils' tests require TensorFlow, unavailable for the pinned Python 3.14.
  # MuJoCo only needs etils at runtime; keep the same Python package set.
  pythonMujoco = pkgs.python3Packages.mujoco.override {
    etils = pkgs.python3Packages.etils.overridePythonAttrs {
      doCheck = false;
      nativeCheckInputs = [ ];
    };
  };

  rosEnv = ros.buildEnv {
    paths = with ros; [
      ros-core
      ament-cmake
      ament-cmake-core
      ament-cmake-python
      ament-cmake-pytest
      ament-index-python
      controller-interface
      controller-manager
      geometry-msgs
      hardware-interface
      imu-sensor-broadcaster
      joint-state-broadcaster
      joint-state-publisher
      joy
      lifecycle-msgs
      pluginlib
      rclcpp
      rcl-interfaces
      rclpy
      realtime-tools
      rosbag2
      robot-state-publisher
      sdformat-urdf
      rviz2
      sensor-msgs
      std-srvs
      teleop-twist-joy
      teleop-twist-keyboard
      tf2-ros
      urdf
      xacro

      # Diagnostics
      diagnostic-msgs
      rqt
      rqt-console
      rqt-runtime-monitor

      # Local odometry, 2D SLAM and occupancy-map export
      robot-localization
      slam-toolbox
      nav2-map-server
    ];
  };

in
assert pkgs.mujoco.version == pythonMujoco.version;
pkgs.mkShell {
  packages = [
    rosEnv
    pkgs.colcon
    pkgs.cmake
    pkgs.gnumake
    ros.gtest-vendor
    pkgs.mujoco
    pkgs.glfw
    pkgs.qt5.qtbase
    pkgs.qt5.qtwayland
    pkgs.python3Packages.numpy
    pythonMujoco
    pkgs.python3Packages.pytest
    pkgs.python3Packages.pyyaml
    pkgs.python3Packages.scipy
    pkgs.python3Packages.cma
  ];

  shellHook = ''
    # Local workspace include/library paths must survive the compiler wrapper.
    export NIX_ENFORCE_PURITY=0
    # CMake must use the Nix compiler wrappers to pick up the ROS link
    # dependencies in NIX_LDFLAGS, even when the host provides GCC and ld.
    export CC="${pkgs.stdenv.cc}/bin/gcc"
    export CXX="${pkgs.stdenv.cc}/bin/g++"
    export PYTHONPATH="${pythonMujoco}/${pkgs.python3.sitePackages}:${pkgs.python3Packages.numpy}/${pkgs.python3.sitePackages}:${pkgs.python3Packages.pyyaml}/${pkgs.python3.sitePackages}:${pkgs.python3Packages.scipy}/${pkgs.python3.sitePackages}''${PYTHONPATH:+:$PYTHONPATH}"
    export QT_PLUGIN_PATH="${pkgs.qt5.qtbase.bin}/${pkgs.qt5.qtbase.qtPluginPrefix}:${pkgs.qt5.qtwayland.bin}/${pkgs.qt5.qtbase.qtPluginPrefix}''${QT_PLUGIN_PATH:+:$QT_PLUGIN_PATH}"

    echo "ROS 2 Jazzy environment"
    echo "ROS_DISTRO=$ROS_DISTRO"
    echo ""

    # Keep CMake's cached make program independent of Nix store hashes. This
    # wrapper preserves ordinary colcon commands and adds the stable executable
    # name only to builds.
    colcon() {
      if [ "$1" = "build" ]; then
        shift
        local has_cmake_args=0
        for arg in "$@"; do
          if [ "$arg" = "--cmake-args" ]; then
            has_cmake_args=1
            break
          fi
        done
        if [ "$has_cmake_args" -eq 1 ]; then
          command colcon build "$@" -DCMAKE_MAKE_PROGRAM=make
        else
          command colcon build "$@" --cmake-args -DCMAKE_MAKE_PROGRAM=make
        fi
      else
        command colcon "$@"
      fi
    }

    cyberbot-build() {
      if (cd ${pkgs.lib.escapeShellArg (toString ./.)} && colcon build "$@"); then
        source ${pkgs.lib.escapeShellArg "${toString ./.}/install/local_setup.bash"}
      else
        echo "Cyberbot build failed; the workspace setup was not sourced." >&2
        return 1
      fi
    }

    if [ -f ${pkgs.lib.escapeShellArg "${toString ./.}/install/local_setup.bash"} ]; then
      source ${pkgs.lib.escapeShellArg "${toString ./.}/install/local_setup.bash"}
    else
      echo "Workspace not built yet. Run cyberbot-build."
    fi
    # The ROS buildEnv exposes gtest_vendor's share files but not its source
    # tree. Add the package output itself so ament_cmake_gtest can resolve the
    # matching src/gtest_vendor directory.
    export CMAKE_PREFIX_PATH="${ros.gtest-vendor}''${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    echo "Run cyberbot-build after workspace changes (no build on shell startup)."
  '';
}
