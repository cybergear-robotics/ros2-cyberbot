{ pkgs ? import <nixpkgs> {
    overlays = [
      (import "${builtins.fetchTarball {
        url = "https://github.com/lopsided98/nix-ros-overlay/archive/master.tar.gz";
      }}/overlay.nix")
    ];
  }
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

in pkgs.mkShell {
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
    export PYTHONPATH="${pkgs.python3Packages.numpy}/${pkgs.python3.sitePackages}:${pkgs.python3Packages.pyyaml}/${pkgs.python3.sitePackages}:${pkgs.python3Packages.scipy}/${pkgs.python3.sitePackages}''${PYTHONPATH:+:$PYTHONPATH}"
    export QT_PLUGIN_PATH="${pkgs.qt5.qtbase.bin}/lib/qt-5.15.19/plugins:${pkgs.qt5.qtwayland.bin}/lib/qt-5.15.19/plugins''${QT_PLUGIN_PATH:+:$QT_PLUGIN_PATH}"

    echo "ROS 2 Jazzy environment"
    echo "ROS_DISTRO=$ROS_DISTRO"
    echo ""

    if (cd ${pkgs.lib.escapeShellArg (toString ./.)} && colcon build --packages-skip cyberbot_gazebo --cmake-force-configure); then
      source ${pkgs.lib.escapeShellArg "${toString ./.}/install/local_setup.bash"}
    else
      echo "Cyberbot build failed; the workspace setup was not sourced. The shell remains available for repairs." >&2
    fi
  '';
}
