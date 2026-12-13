# Build

Build the firmware in its devcontainer or Nix environment. To test the C core
from the firmware repository root:

```bash
cmake -S components/balance/test/host -B build/balance-portable
cmake --build build/balance-portable
ctest --test-dir build/balance-portable --output-on-failure
```

In the ROS workspace's Nix environment:

```bash
colcon build --packages-up-to cyberbot_balance
source install/local_setup.bash
colcon test --packages-select cyberbot_balance
colcon test-result --verbose
```

ROS exports `cyberbot_balance::balance` and installs `configure`, `lqr_tuner`,
and `lqr_tui`. See the [tuning guide](tuning.md) and [LQR reference](lqr.md).
