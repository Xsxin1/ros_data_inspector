# Contributing

Thanks for your interest in contributing to ROS Data Inspector.

## Development setup

Use ROS 2 Humble and install the dependencies listed in [README.md](README.md).

Build the package:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select ros_data_inspector
```

Run tests:

```bash
source /opt/ros/humble/setup.bash
QT_QPA_PLATFORM=offscreen colcon test --packages-select ros_data_inspector --event-handlers console_direct+
colcon test-result --verbose
```

Check whitespace before submitting changes:

```bash
git diff --check
```

## Pull requests

- Keep changes focused and include tests when behavior changes.
- Do not commit generated directories such as `build/`, `install/`, `log/`, or `reports/`.
- Do not commit local CSV exports or process notes.
- Describe the user-facing behavior change and the verification you ran.
