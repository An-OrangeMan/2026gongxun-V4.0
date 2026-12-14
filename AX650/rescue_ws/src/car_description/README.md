# car_description

三轮全向小车、N10P 雷达和 JY901P 的 URDF 描述（ROS 2）。

整车作为一个刚体 `base_link`，雷达作为 `laser` 通过 fixed joint 挂在
`base_link` 上，扫描平面中心是 `(0, 0, 90 mm)`。倒装后的扫描方向按实物在 RViz 中复核。

JY901P 的 `imu_link` 固定在顶部圆盘中央，盘面离地约 121 mm。待装车，按 IMU 平放、X 朝车头、Z 朝上建模。装车后按实际安装姿态复核固定转角。

## 目录结构

```
car_description/
├── urdf/car.urdf            # 机器人描述
├── launch/display.launch.py # robot_state_publisher + rviz2
├── rviz/display.rviz        # Fixed Frame = base_link
├── meshes/base_link.STL     # 21.8 MB / 436k 三角面
├── CMakeLists.txt
├── package.xml
└── README.md
```

## 关键：网格偏移

`base_link.STL` 导出时选用了「X 前 / Z 上」的坐标系，**朝向是对的**（原始模型
是 Y 上 / Z 前，导出时已经被转正），所以 `rpy` 是全零。

但那个坐标系的原点仍在模型原点上，只提供了旋转、没有平移；车体离模型原点约
0.9 m。实测 STL 里 `CS_BASE` 位于 `(130.3, 885.6, 15.9) mm`，所以 `car.urdf` 里用：

```xml
<origin xyz="-0.1303 -0.8856 -0.0159" rpy="0 0 0"/>
```

把网格反向平移，让 `CS_BASE` 与 `base_link` 原点重合。

**如果你以后用 `CS_BASE` 作为“输出坐标系”重新导出 STL**，这一行要改回
`xyz="0 0 0"`，否则会平移两次。

平移后的实测包围盒：

| 方向 | 范围 (mm) |
|---|---|
| x | -129.0 ~ 153.3 |
| y | -127.5 ~ 127.4（左右对称，符合预期） |
| z | 0.0 ~ 121.0（轮子最低点在地面） |

## 快速开始

```bash
mkdir -p ~/car_ws/src
cp -r car_description ~/car_ws/src/
cd ~/car_ws
colcon build --packages-select car_description
source install/setup.bash

ros2 launch car_description display.launch.py
```

## 验证

```bash
ros2 run tf2_ros tf2_echo base_link laser
# 期望平移 [0.000, 0.000, 0.090]
ros2 run tf2_ros tf2_echo base_link imu_link
# 期望平移 [0.000, 0.000, 0.121]
```

## 常见问题

**模型不显示 / 报 file not found**
`meshes/base_link.STL` 不存在或文件名大小写不对。

**模型偏到一边去了**
`<origin>` 那行被改过。恢复成 `-0.1303 -0.8856 -0.0159` 试试。

**车头方向不对**
`base_link` 的 +X 应指向车头。如果整车在 RViz 里绕 Z 转了个角度，
说明建 `CS_BASE` 时 X 轴方向和模型默认轴不一致，改 `rpy` 的第三个值即可。

**rviz 配置报错**
删掉 `launch/display.launch.py` 里 `arguments=['-d', rviz_file]` 那行，
手动设 Fixed Frame 并添加 RobotModel。

## 后续扩展

- 需要轮子转动：把三个轮子拆成独立零件，各自加 `continuous` 关节。
- 需要仿真：给 `base_link` 补 `<inertial>` 和 collision 几何。
- 定位导航使用 `base_link` 作为底盘坐标，并在 Nav2 中传入车身轮廓。
