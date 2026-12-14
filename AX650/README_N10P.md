# AX650 · 镭神 N10P 串口联调

现场 N10P 通过载板四针 UART4 接入 AX650，串口路径为 `/dev/ttyS4`。

```sh
python3 /root/G/n10_serial_check.py /dev/ttyS4
```

脚本使用 Python 3 标准库，按 460800、8N1 读取，最多等 3 秒，校验 10 个测量帧并显示首帧角度和两路回波的距离样本。退出时恢复串口设置。请在串口空闲时运行。

## 协议与资料

- N10P 测量帧为 108 字节，以 `A5 5A 6C` 开头。末字节为前 107 字节之和的低 8 位。每帧有 16 个角度位置，每个位置的两路回波各含 2 字节大端距离（毫米）和 1 字节强度。
- 起始角在字节 5–6，结束角在字节 105–106，均为大端值除以 100 得到角度。字节 103–104 为保留位。偏移从 0 开始。
- 原厂资料全套在 `/root/G/N10系列激光雷达附送资料`。在其中的 `N10系列雷达客户资料V5.0_20240822` 下，`4.产品手册/N10P` 有用户手册和通讯协议，`7.STM32例程资料/N10P串口` 的读取说明第 8–9 页有接线与串口数据表。
- `8.Python例程资料` 保留了原厂 UART 和 UDP 示例，UART 示例默认使用 Windows COM 口并依赖 pyserial。板上请用上面的实测命令。 `1.ROS1_SDK` 和 `2.ROS2_SDK` 保留驱动源码及说明。


## ROS2 Humble 与 RViz2

已编译的厂商 ROS2 工作空间在 `/root/G/ros2_ws`。N10P 使用 `lsn10p_launch.py` 与该型号的 UART 配置，串口为 `/dev/ttyS4`，扫描发布到 `/scan`，坐标系为 `laser`。

重启后，在 AX650 上打开终端启动雷达驱动：

```sh
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=73
source /root/G/ros2_ws/install/setup.bash
ros2 launch lslidar_driver lsn10p_launch.py
```

在 AX650 图形桌面的另一个终端打开 RViz2：

```sh
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=73
ros2 run rviz2 rviz2 -d /root/G/N10P.rviz
```

若已有雷达驱动占用串口，先关闭该驱动，再执行串口复测。
