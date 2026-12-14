# 现场初赛联调

比赛入口为 `rescue_navigation/match.launch.py`。原来用于 RViz 手动给目标的 `bringup.launch.py mode:=navigation` 继续使用原流程。两个入口各自管理底盘串口，一次只运行一个。比赛模式不要另开 GC 的 `rescue.launch.py`、`gc_mcu_bridge`、`gc_chassis_manager` 或 `gc_mission`。

本仓库的海康源码、配置与标定工具位于 [`../GC/`](../GC/README.md)，部署位置为 `/root/GC/`；本目录部署到 `/root/G/rescue_ws/`。本次合入阶段识别、ROI2/ROI3 停靠及 20000 μs 提亮标定代码，尚未在 AX650 上重新构建或实车验收。

## 开机前

- 使用支持 `0x05` 相对定角、`0x81` 旋转状态和按键比赛启动的 STM32 固件。上电时保持静止等待板载 IMU 校准。KEY1 两轮选择后等待上位机。普通导航模式仍可使用原协议。
- 当前实车端口按 USB 物理路径配置。末尾 `1.1` 为 STM32，`1.2` 为 JY901P，板载 `/dev/ttyS4` 为雷达。海康工业相机使用 MVS。
- 在 `config/match.yaml` 校准四个点和 `loaded_bounds`。坐标对应三轮旋转中心。当前点位、视距、带料外形、进退距离和航向增益是实车标定的起点。地图 X 正向朝蓝区，Y 正向朝图右。A 红物资、B 红伤员、C 蓝伤员、D 蓝物资，红方车头朝图上，蓝方朝图下。
- 调试前确认 N10P 倒装的前方和左右、IMU 逆时针角度增加。固定好车后核对抬杆 0、落杆 1。用实测的前伸长度覆盖挡杆和物料，同时更新裸车 footprint。二维雷达对低矮斜坡和小方块可能没有回波。
- 海康相机和 GC 的 HSV 颜色识别共用 `/root/GC/config/vision.yaml`，包括相机序列号、曝光、软件提亮、五类颜色阈值、取料 ROI1、入口对准 ROI2、后端紫边停车 ROI3 和跟踪参数。当前请求曝光为 **20000 μs**；先在标定工具调 Gamma/软件增益至画面清楚，再重新标定五类 HSV。预览、取样和正式识别使用同一亮度查表；旧 40000 μs 阈值仅保留供重标。
- 在 `/root/GC/config/mission.yaml` 实测填写 `pixel_to_deg`。比赛入口检查 `arming` 下的 `hik_camera_verified`、`material_colors_verified`、`camera_geometry_verified`、`mechanism_verified`、`docking_geometry_verified`、`navigation_goals_verified`。只在对应环节实测通过后确认，不能因文件已有 ROI 就全部置为真。G 使用自己的底盘协议、任务流程和四入口目标点。
- `gc_vision` 发布原始观测，由 G 内的 `DockingController` 根据 ROI2/ROI3 闭环停靠。本版不再等待 `/gc/vision/entry` 的 `inside` 或额外外部送达结果；首件 A 放料后的绿色核查仍保留。

## 安全区边界

使用 `arena_wall_only.yaml` 或 `arena_with_safety_zones.yaml` 时，RViz 导航和比赛模式会自动启动 `arena_map`。AMCL 继续读取原始 `/map`。默认用外墙图定位，避免把雷达看不到的低围栏当作定位特征。建图和其它地图不添加比赛禁入区。

全局和局部代价地图通过静态层读取 `/arena/navigation_map`。两区含斜坡和内部整块标记为占用，名义范围为 `1.14 ≤ |x| ≤ 1.50 m`、`|y| ≤ 0.33 m`，贴边栅格也算占用。激光障碍层继续工作。RViz 加一个 Map 显示项，订阅 `/arena/navigation_map`，可靠性设 Reliable，持久性设 Transient Local。可叠加显示 `/global_costmap/costmap` 和 `/local_costmap/costmap`。

比赛程序额外用 `map → base_link` 检查车身旋转和平移后的预计边缘。转运时考虑推杆和货物外形，入口推送和后退时用启动参数 `footprint` 的车身外接矩形保护底盘，允许推杆向外伸。默认车身离斜坡至少预留 2 cm 设计余量，`bay_margin` 可调。实际间隙受定位误差和制动距离影响，需实测。若推杆够不到，请复核杆长、外形和定位，不能用“空载”代替正确半区的入区确认。

## 编译和隔离测试

先按 [GC 视觉操作流程](../GC/docs/运行操作流程.md) 同步并构建视觉模块；需要相机 MVS SDK 和匹配架构的 ROS 环境。下方是已具备依赖时的 G 增量构建与隔离测试命令，不是本次板端测试通过记录。切换热点或 IP 后，如果预览有画面但 ROS 收不到 `/hik/image_raw`，先退出旧预览，再从新的 ROS 环境启动相机。

```bash
source /opt/ros/humble/setup.bash
cd /root/GC/ros2_ws
colcon build --packages-up-to gc_robot_control
source /root/GC/ros2_ws/install/local_setup.bash
source /root/G/ros2_ws/install/local_setup.bash
cd /root/G/rescue_ws
source install/local_setup.bash
colcon build --packages-select rescue_navigation --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/local_setup.bash
source /root/GC/ros2_ws/install/local_setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=119 python3 -B -m unittest discover -s src/rescue_navigation/test -v
```

测试将串口替换为本机套接字，使用 GC 动作客户端和底盘动作服务，模拟 STM32 心跳、Nav2 结果、物料框、停靠几何和新停车反馈。故障用例会打印 `STM32_TURN_ERROR` 和取消日志，最终看 unittest 的测试结果。此命令不启动雷达、相机或实车。只在已经构建过 YALIO 及 car_description 的板上使用上述增量构建。新工作区按 README 先构建依赖。

## 启动

先加载上面的四个 ROS 环境。默认启动海康驱动和 `gc_vision`。如果已在同一 ROS 域运行海康预览并能收到 `/hik/image_raw`，追加 `start_camera:=false`。如果相机和 `gc_vision` 均在该域运行，追加 `start_gc:=false`。其他 ROS 域里的预览也会占用相机，需要先停预览或统一域。

```bash
export ROS_DOMAIN_ID=73
export MVS_ROOT=/root/GC/vendor/MVS
export MVCAM_SDK_PATH="$MVS_ROOT"
export MVCAM_COMMON_RUNENV="$MVS_ROOT/lib"
export MVCAM_SOFTWARE_LIBENV="$MVS_ROOT/lib"
export MVCAM_GENICAM_CLPROTOCOL="$MVS_ROOT/lib/CLProtocol"
export LD_LIBRARY_PATH="$MVS_ROOT/lib/aarch64:$MVS_ROOT/lib/CLProtocol/Linux64_aarch64:${LD_LIBRARY_PATH:-}"
ros2 launch rescue_navigation match.launch.py
```

1. 把车放到本队出发区，车头朝本队一侧，垂直于安全区入口。短按切换出发区、长按一秒确认，松开后用同样的方法选红蓝。
2. 位置初始化只在两轮选择完成后发生。上位机等待定位、导航、IMU、雷达、轮速和视觉就绪。用 `ros2 topic echo /mission/context` 查看当前阶段和等待原因。
3. OLED 显示 READY 后短按 KEY1 一次。系统记录此刻的 IMU 航向并开始计时。运行中不需要在 RViz 点目标。停止后本轮不能自动重启。
4. 软件停机使用 `ros2 topic pub --once /mission/stop std_msgs/msg/Bool '{data: true}'`。这条命令锁定当前任务，并取消导航请求。实车测试时保留物理断电方式。

## 控制与视觉交接

| 阶段 | 运动来源 | 进入下一阶段的条件 |
|---|---|---|
| WAIT、READY | 停车 | 同一组选区收到 0x84 |
| START_CLOSE、OBSERVE | 仅开局落杆并使用 Nav2 导航到观察点 | 指令反馈、导航成功且车轮停下 |
| PICKUP | GC 按颜色选料、跟踪和对准，抬杆接近目标 | 停稳后复核目标在取料框内，落杆指令完成 |
| PICKUP_STOP、RESTORE | 停稳后根据 JY901P 算出回到开局朝向的相对转角，交给 STM32 闭环执行 | 收到定角完成和停稳反馈，复核航向后交给导航 |
| CARRY | Nav2 规划路径，三轮横移和 JY901P 航向闭环 | 到达物资或伤员入口前并停车 |
| DOCK_ALIGN、DOCK_STOP | 仅横移，将所选半区入口中点移入 ROI2，然后停车 | 中点稳定且取得停车命令后的新图像与真实停稳反馈 |
| DOCK_FORWARD、DOCK_STOP | 沿对齐方向直行，跟踪后端横向紫边 | 后紫边进入 ROI3 即先停车，再等待独立稳定帧与新停稳反馈 |
| DROP_STOP、RELEASE | 保持停车后抬杆/开爪 | 收到本次开爪请求之后的新端点反馈；非首件转入后退 |
| FIRST_GREEN_CHECK | 首次绿色任务停车复核，使用开爪完成后的新模式海康图像 | 连续独立帧确认绿色物料在紫框内；超时则本趟未确认，下趟仍 A |
| REVERSE | 保持原航向，里程计测距后退 | 停稳后直接进入下一趟 PICKUP，由 GC 旋转找料，跳过开局观察点 |

`DOCK_HOLD` 表示停靠观测/反馈失效或超时，输出停车并保留具体原因，不继续开爪。前进距离还受 `entry_max_travel` 的里程计守卫约束；横移不消耗这段前进距离预算。

`/mission/cmd_vel` 是比赛模式下唯一接到底盘的速度话题。`/cmd_vel_nav` 为 Nav2 平滑前的内部话题。转运使用 `ComputePathToPose` 周期重规划，独立做全向路径跟踪，平移向量合成限幅 0.50 m/s。定位、雷达、IMU 或可靠的视觉输入丢失会停车。杆的反馈仅表示 PWM 目标角度已写完。任务时间上限 180 秒。

## 视觉组通信接口

海康节点向 `gc_vision` 提供图像。后者发布 `/gc/vision/observations`（std_msgs/String 内的 JSON）和 `/gc/vision/ready`（std_msgs/Bool）。`rescue_match` 内的 `gc_link.py` 直接使用原 `Frame`、`Tracker` 和 `MissionController` 的视觉步骤，每帧处理一次。旋转搜索和连续平移走速度话题。短距离后退由上位机根据里程计测量。

G 在 `/mission/context` 发布当前 `phase`；视觉默认 `perception_mode=auto`，按阶段选择检测。PICKUP 只检测绿/黑三角/橙/蓝物料，DOCK_* 与 DROP_STOP 只检测紫边/黑细分隔线，FIRST_GREEN_CHECK 只检测绿块/紫框，其余等待及导航阶段 idle。上下文缺失、非法或超过 1 秒时进入 idle。无 G 的独立检测预览须显式传 `-p perception_mode:=materials` 或 `docking`。

观测带 `perception_mode`、`frame_id` 和源图年龄折算的单调时间 `at`。G 切阶段后等待对应模式、采集时间晚于切换时刻的新帧，等待期间保持零速；同一模式内部阶段切换不重复清空交接门。超过 1 秒仍未得到匹配模式则停止任务，图像失效、硬件故障和比赛总时限继续执行原有停止规则。SDK 和 ROS 图像链路只保留最新帧，动作回执与导航事件仍按原事务处理。

### 定角和杆动作回执

比赛模式由 `chassis_serial` 提供 `/gc/mcu/execute_action`（`gc_interfaces/action/ExecuteMcuAction`）。`rescue_match` 用 GC 原有的 `McuActionPort` 发起动作并接收结果。同一时刻只执行一个动作。只启动比赛入口即可，不要再启动 GC 独立的扩展串口桥。此处的动作服务仅用于已选区、比赛运行阶段。

| GC 请求 | STM32 串口 | 何时返回成功 |
|---|---|---|
| `ROTATE_MDEG=33`，相对角度，单位千分之一度 | `0x05`，有符号小端，单位十分之一度。顺时针 5° 对应 -5000 转为 -50 | 本次先见 `0x81` 的 flags 位 `0x10`，随后见 `0x20` 且 feedback 的 `0x01` 已置位 |

STM32 串口帧的编码分辨率是 **0.1°**，但当前固件仅接受 `abs(angle) >= 10` 个 0.1° 单位，即 **最小 1°**。ROS `ROTATE_MDEG` 使用毫度，所以 `chassis_serial.py` 接收范围为 ±1000～±360000 毫度，再量化到 STM32 的 0.1° 字段。比如 0.1° 可编码，但当前固件不会执行，会导致动作等待超时；视觉纠偏配置最小值保持 1°。改动需同时核对并更新 STM32 `navigation.c` 的下限和上位机动作门槛。
| `GRIP=3`，抬杆 0、落杆 1 | `0x03` | feedback 对应位为 `0x02` 或 `0x04`，表示舵机 PWM 指令已写完。物料是否抓牢或入区仍由视觉判断 |

转动中不向串口发送速度帧，零速帧也会取消下位机定角。回报错误位 `0x40`、中断或取消时向客户端返回失败。旧的完成位、仅收到请求、仅车轮停稳都不会触发下一步。上位机通过 `/mission/context` 的 `action`、`action_status`、`action_error` 显示最近一次动作及结果。需要逐帧核对时查看 `/chassis/feedback`，高字节是 flags，低字节是 feedback。

### ROI 停靠和任务接口

| 接口 | 内容和用途 |
|---|---|
| `/gc/vision/observations` | `std_msgs/String` JSON；物料框、紫框、分隔线/紫边/左右入口中点等原始测量，按 `perception_mode` 只提供当阶段需要的内容 |
| `/gc/navigation/cargo_task` | G 取料完成后发布 `task_id/mode/destination/side/slot/team/start_zone`，将当次货物与导航目标绑定 |
| `/gc/navigation/entry_arrived` | G 真实到达入口前且停车后发布一次任务绑定事件；随后开始 ROI2/ROI3 停靠，不表示本趟已经放料完成 |
| `/mission/context` | 当前任务、阶段、等待原因、`task_id`、`first_green_verified`、`placement_confirmed` 及停靠状态，供视觉切模式与只读诊断 |

`docking` 观测包含 `left_midpoint/right_midpoint/purple_edges/divider`。入口中点由外侧紫边与内部黑色细分隔线计算；A/B 用左半区中点，C 用右半区中点。黑分隔线不按黑三角物料分类，也不允许使用外紫框中心代替所选半区中点。后紫边与前紫边必须可区分，失去已关联的后紫边就停车。

ROI3 停稳并开爪完成后，本趟按当前流程结束，不等待旧 `/gc/vision/entry` 或雷达外部送达确认。首件 A 另要求 `ordinary` 目标经跟踪确认、中心位于 `purple_regions` 内且连续新帧稳定；核查只消费开爪完成后、`verify_first_green` 模式的新图。超过 `first_green_check_timeout_s`（当前 1.5 秒）未确认则后退，下趟继续 A；确认且后退完成后 `first_green_verified` 才变为真。取料 A/B/C 与安全区入口编号 `slot` A/B/C/D 是两套含义。

## 单独测试相对转角

先结束占用 STM32 和 JY901P 串口的驱动。小车放在有转动余量的空地，固定好传感器。以下命令无需选区、OLED 或 Nav2。

```bash
source /opt/ros/humble/setup.bash
source /root/GC/ros2_ws/install/local_setup.bash
cd /root/G/rescue_ws/src/rescue_navigation/scripts
python3 turn_yaw.py --status
```

- `--status` 只读下位机心跳。诊断版未就绪时还会发 0x85 说明原因。板载 IMU 就绪后，`python3 turn_yaw.py -5` 使用 STM32 的 0x05 命令顺时针转 5°。
- 外接 JY901P 固定在车上时，`ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=117 python3 vision_right90.py -5` 使用 AX650 角度闭环，向底盘发 0x01 速度指令。此测试会自动启停两个串口驱动。输入范围为正负 1° 到 90°，省略参数沿用顺时针 90°。终端输出 JY901P 测得的相对转角。它不能验证板载 IMU。
- 两种测试均以当前车头为起点，负数顺时针，正数逆时针。试转时底盘要能随车轮转动，架空车轮无法验证角度闭环。
