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

  rosEnv = ros.buildEnv {
    paths = with ros; [
      ros-core
      ament-cmake
      ament-cmake-core
      ament-cmake-python
      ament-cmake-pytest
      ament-index-python
      controller-interface
      geometry-msgs
      hardware-interface
      joint-state-publisher
      joy
      lifecycle-msgs
      pluginlib
      rclcpp
      rcl-interfaces
      rclpy
      rosbag2
      robot-state-publisher
      sdformat-urdf
      rviz2
      sensor-msgs
      std-srvs
      teleop-twist-joy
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
pkgs.mkShell {
  packages = [
    rosEnv
    pkgs.colcon
    pkgs.qt5.qtbase
    pkgs.qt5.qtwayland
    pkgs.python3Packages.numpy
    pkgs.python3Packages.pytest
    pkgs.python3Packages.pyyaml
    pkgs.python3Packages.scipy
  ];

  shellHook = ''
    # Local workspace include/library paths must survive the compiler wrapper.
    export NIX_ENFORCE_PURITY=0
    export PYTHONPATH="${pkgs.python3Packages.numpy}/${pkgs.python3.sitePackages}:${pkgs.python3Packages.pyyaml}/${pkgs.python3.sitePackages}:${pkgs.python3Packages.scipy}/${pkgs.python3.sitePackages}''${PYTHONPATH:+:$PYTHONPATH}"
    export QT_PLUGIN_PATH="${pkgs.qt5.qtbase.bin}/${pkgs.qt5.qtbase.qtPluginPrefix}:${pkgs.qt5.qtwayland.bin}/${pkgs.qt5.qtbase.qtPluginPrefix}''${QT_PLUGIN_PATH:+:$QT_PLUGIN_PATH}"

    echo "ROS 2 Jazzy environment"
    echo "ROS_DISTRO=$ROS_DISTRO"
    echo ""

    cyberbot-build() {
      if (cd ${pkgs.lib.escapeShellArg (toString ./.)} && colcon build --packages-skip cyberbot_gazebo cyberbot_controller "$@"); then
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
    echo "Run cyberbot-build after workspace changes (no build on shell startup)."
  '';
}
