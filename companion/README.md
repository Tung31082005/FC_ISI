# companion/ – Jetson & PC side of the FC_ISI system

| Folder | Runs on | What |
|---|---|---|
| `jetson/pixhawk_imu/` | Jetson | Reads the Pixhawk 2.4.8 6-axis IMU over micro-USB (`imu_stream` firmware), Xsens-compatible output (ROS 2 `/imu/data`, FLU) |
| `jetson/vio_link/` | Jetson | Sends VIO pose (x, y, z), feature-point map and feature image to the PC over Ethernet (UDP) |
| `pc/vio_viewer.py` | PC | Live viewer + CSV logger for the VIO link |
| `tests/` | anywhere | `python3 -m unittest discover -s tests -v` |

Full guide (Vietnamese): [docs/JETSON_PIXHAWK_IMU_VIO.md](../docs/JETSON_PIXHAWK_IMU_VIO.md)
