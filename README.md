# ROS Data Inspector

ROS Data Inspector is a ROS 2 desktop application for collecting, viewing, saving, importing, and analyzing runtime topic data. It combines a Qt5 GUI with ROS 2 topic discovery and message introspection so numeric fields from ROS topics can be inspected and compared interactively.

## Features

- Discover ROS 2 topics and selectable message fields.
- Subscribe to runtime topic data and visualize time-series values.
- Save and import CSV/JSON data.
- Analyze sampling rate, statistics, FFT results, outliers, and noise distributions.
- Compare multiple data sources in the GUI.
- Generate QQ plots from CSV data with the helper script in `scripts/`.

## Requirements

- Ubuntu with ROS 2 Humble sourced from `/opt/ros/humble` or an equivalent ROS 2 Humble installation.
- C++17 compiler.
- Qt5 Core, Widgets, Concurrent, and optionally QtCharts.
- Eigen3.
- FFTW3.
- Python 3 for helper scripts.

Install common system dependencies on Ubuntu:

```bash
sudo apt update
sudo apt install \
  ros-humble-desktop \
  qtbase5-dev \
  libqt5charts5-dev \
  libeigen3-dev \
  libfftw3-dev \
  python3-pip
```

## Build

From the workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select ros_data_inspector
source install/setup.bash
```

## Run

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run ros_data_inspector ros_data_inspector
```

## Test

For headless environments, use Qt's offscreen platform plugin:

```bash
source /opt/ros/humble/setup.bash
QT_QPA_PLATFORM=offscreen colcon test --packages-select ros_data_inspector --event-handlers console_direct+
colcon test-result --verbose
```

## QQ plot helper

Install script dependencies:

```bash
python3 -m pip install -r scripts/requirements.txt
```

Generate a QQ plot from a numeric CSV column:

```bash
python3 scripts/qq_plot.py --file data.csv --column value --output reports/qq_plot.png
```

The default output directory `reports/` is ignored by git.

## Repository hygiene

Generated ROS/colcon outputs (`build/`, `install/`, `log/`), local VS Code databases, local CSV exports, generated reports, and process notes are intentionally ignored.

## License

This project is licensed under the Apache License 2.0. See [LICENSE](LICENSE).

## Maintainer

xsxin <xsxin123@163.com>
