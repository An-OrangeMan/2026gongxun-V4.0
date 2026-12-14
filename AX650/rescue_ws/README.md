# AX650 智能救援建图导航

比赛入口、按键、四个入口点和视觉通信见 [现场初赛联调](MATCH.md)。

使用 ROS 2 Humble、N10P 二维雷达、SLAM Toolbox 和 Nav2。雷达里程计复用 YALIO 的点到线匹配库，从 TF 读取安装位置和姿态，发布 `/odom` 和 `odom → base_link`。Nav2 采用全向运动模型，速度指令包含前进、横移和转向。

## 在 AX650 上编译

源码工作区部署到 `/root/G/rescue_ws`。`/root/G/ros2_ws` 提供已经安装的雷达驱动。

```bash
source /opt/ros/humble/setup.bash
source /root/G/ros2_ws/install/setup.bash
cd /root/G/rescue_ws
colcon build --symlink-install --packages-up-to rescue_navigation car_description \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

`rescue.repos` 固定了 YALIO 源码版本。AX650 已有依赖源码。新工作区可以用 `vcs import src < rescue.repos` 拉取依赖。

## N10P 驱动参考

原厂 ROS 2 SDK 位于 AX650 的 `/root/G/N10系列激光雷达附送资料/N10系列雷达客户资料V5.0_20240822/2.ROS2_SDK/lslidar_ros2/lslidar_driver.zip`。本工程复用 `lsn10p_launch.py` 和 AX650 上已经适配板载 UART4（`/dev/ttyS4`）的 `lslidar_n10p_uart.yaml`，以 `N10Plus` 模式发布 `laser` 坐标系的 `/scan`。原厂配置的扫描频率为 10 Hz，角度裁剪参数为 `[0]`。按照实际扫描覆盖，工程直接接入 `/scan`。原厂参数 `is_pretreatment` 的转换作用于点云，`/scan` 的安装位姿由 URDF 中的固定 TF 提供。

如果板上已有驱动在发布 `/scan`，启动本工程时传 `start_lidar:=false`。检查原始扫描时可以用板上已有的 RViz 配置 `rviz2 -d /root/G/N10P.rviz`。

## 把实车接入

- `base_link` 以三万向轮的旋转中心为原点，`+X` 朝推料方向，`+Y` 朝左，`+Z` 朝上。
- 实车 URDF 提供 `base_link` 到 `/scan.header.frame_id` 的固定变换。N10P 驱动当前使用 `laser`，按实车填写安装偏移和倒装姿态。已有节点发布这条 TF 时，可省略启动命令中的 `urdf` 参数。
- 打开 RViz，在 `base_link` 坐标系下看 `/scan`，先检查纸箱或围栏是否显示在实际一侧。接着手推前进和横移各 50 cm，检查 `/odom` 的方向和距离。
- 首次导航用实测车身轮廓，包括推板的伸出部分。
- `car_description` 已提供 JY901P 的 `base_link → imu_link` 固定变换。若另有融合节点负责 `/odom` 和 `odom → base_link`，启动时传 `odom_source:=external`。

## JY901P

AX650 上以 `imu_port` 指定 JY901P 的 USB 串口，串口参数为 9600 8N1。`/imu/data_raw` 发布 `imu_link` 下的角速度（rad/s）和加速度（m/s²），`/imu/euler` 的 `x/y/z` 对应滚转、俯仰和航向（rad）。[维特智能串口协议](https://wit-motion.yuque.com/wumwnr/ltst03/vl3tpy)

雷达里程计用安装 TF 将角速度转换到 `base_link`，用车体 Z 轴角速度给扫描匹配提供转角初值。比赛模式在正式启动时记下相对零点，转运、投放和后退使用 JY901P 航向闭环。

## STM32 底盘串口

下位机的 micro USB 接 AX650。用 `ls -l /dev/serial/by-path/` 查看物理 USB 口。当前 JY901P 和下位机的 USB 芯片标识相同，用各自的 `by-path` 路径区分。

传入 `chassis_port` 时，`chassis_serial` 使用 115200 8N1 读取状态。收到有效状态后，按 25 Hz 把 `/cmd_vel` 的 `linear.x`、`linear.y`、`angular.z` 分别换成 mm/s、mm/s、mrad/s，以小端带符号整数发送 `AA 55 01` 速度帧。前进、左移和逆时针旋转为正。

速度中断 200 ms、状态中断 300 ms 或正常退出时，节点结束速度发送，并在此前已发送过速度时发 `0x02` 清除下位机的上位机指令。下位机本身也会在速度超时后释放上位机控制，根据遥控是否在线切换控制源。

KEY1 分两轮选择。短按松手只更新 OLED，按住约 1 秒确认。先确认出发区 1–4，松手后再确认安全区（红 1，蓝 2）。两次确认后 OLED 保留选择。比赛模式收到 READY 后短按正式启动并锁定按键。AX650 用 `std_msgs/msg/UInt8` 发布以下消息：

- `/chassis/start_zone` 在第一次确认时发布出发区号。
- `/chassis/safety_zone` 和 `/chassis/start_request` 在第二次确认时分别发布安全区号和出发区号。

`/chassis/status_flags` 是固件状态位。bit 0 表示当前使用遥控，bit 1 表示当前无速度指令且遥控离线。

## 静态场地地图

`maps/arena_with_safety_zones.pcd` 包含地面、四周围栏和两个安全区。安全区按图纸尺寸建模，入口斜坡高 20 mm，中隔板高度暂按 20 mm 处理。地图中心为 `(0, 0)`，`+X` 指向图纸下方的蓝方安全区。把同名 YAML 和 PGM 复制到 AX650 的 `/root/G/rescue_ws/maps/`，即可用下方的定位导航命令。实车扫描平面高于安全区围栏时，使用 `maps/arena_wall_only.yaml` 定位。

## 实车建图（可选）

在空场保留围栏和固定结构，低速手推或遥控小车，回到出发点后在 RViz 看围栏是否重合。以下 `rescue_urdf` 指向实测 URDF。

```bash
rescue_urdf=/root/G/rescue_ws/src/car_description/urdf/car.urdf
ros2 launch rescue_navigation bringup.launch.py mode:=mapping urdf:="$rescue_urdf"
```

另开已加载工作区的终端，保存地图图像和 YAML。

```bash
cd /root/G/rescue_ws
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/arena"
```

## 定位导航

将静态地图的 YAML 路径传给 `map`，启动 AMCL 和 Nav2。使用实扫地图时，填对应的 YAML 路径。`rescue_footprint` 应填按底盘坐标测得的多边形顶点，单位为米，写成 `[[x1,y1],[x2,y2],[x3,y3],...]`。下方命令读取已经设置好的实际值。

```bash
cd /root/G/rescue_ws
rescue_urdf=/root/G/rescue_ws/src/car_description/urdf/car.urdf
rescue_imu_port=/dev/serial/by-path/platform-xhci-hcd.0.auto-usb-0:1.4:1.0-port0
rescue_chassis_port=/dev/serial/by-path/platform-xhci-hcd.0.auto-usb-0:1.1:1.0-port0
ros2 launch rescue_navigation bringup.launch.py mode:=navigation \
  urdf:="$rescue_urdf" map:="$PWD/maps/arena_with_safety_zones.yaml" footprint:="$rescue_footprint" \
  imu_port:="$rescue_imu_port" chassis_port:="$rescue_chassis_port"
```

在导航模式中，`arena_with_safety_zones.yaml` 和 `arena_wall_only.yaml` 会启用 KEY1 开局定位。出发区 1–4 按图的左上、右上、左下、右下取中心位置。让小车前后轴与图的左右边线平行，红区车头朝图上（`yaw = π`），蓝区车头朝图下（`yaw = 0`）。两轮确认后 `chassis_serial` 发布 `/initialpose` 给 AMCL。

实扫地图用 RViz 的 **2D Pose Estimate** 设置初始位姿。用 RViz 核对扫描与地图围栏贴合后，再发导航目标。

`mode:=robot` 用于单独联调雷达和里程计。回放外部 `/scan` 时传 `start_lidar:=false`，使用 `/clock` 时传 `use_sim_time:=true`。`config/slam.yaml` 和 `config/nav2.yaml` 中的速度、容差和分辨率是首轮调试值。
