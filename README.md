# 2026gongxun V4.0

智能救援机器人的 STM32 固件、AX650 导航和海康视觉源码。

| 目录 | 用途 | 板端对应位置 |
|---|---|---|
| [`AX650/rescue_ws/`](AX650/rescue_ws/README.md) | 现有 G 工程：定位、Nav2、比赛总控、唯一底盘串口及视觉交接 | `/root/G/rescue_ws/` |
| [`AX650/ros2_ws/`](AX650/README_N10P.md) | N10P 雷达驱动工作区 | `/root/G/ros2_ws/` |
| [`AX650/GC/`](AX650/GC/README.md) | 新合入的单海康视觉：MVS 采图、按阶段 HSV/几何识别、ROI 停靠、亮度/颜色标定和离线性能工具 | `/root/GC/` |
| [`2026gongxun V4.0/`](<2026gongxun V4.0/README.md>) | STM32 工程与厂商资料；固件工程位于 `Project/2026gongxun/` | 通过现有 STM32 工具链构建烧录 |
| [`car_description/`](car_description/README.md) | 车体模型；G 工作区内也保留对应模型包 | 按导航说明配置 URDF |

比赛联调以 [G 现场流程](AX650/rescue_ws/MATCH.md) 为入口，视觉配置、运行、标定和性能记录见 [GC 说明](AX650/GC/README.md)。重复的 G 脚本直接更新在 `rescue_ws/src/rescue_navigation/scripts/`；独立视觉部分集中放在 `AX650/GC/`，不另放一套 G 总控副本。

本轮视觉默认曝光 **20000 μs**，标定工具可调 Gamma/软件增益，正式识别使用相同亮度处理。现有五类 HSV 保留旧标定数值，需要连接相机后重新采样。只运行视觉时不启动底盘串口；比赛时由 G 独占控制，不同时启动 GC 独立比赛入口。

本次为源码合入和离线验证，尚未重新部署 AX650、完成 ROS 2/MVS 实机编译或确认真实相机 FPS。离线处理耗时与实车采集帧率分别记录，不能将本机测试作为硬件验收。

迁移后 **155 项离线测试全部通过，无跳过**。目录映射、合并差异、验证范围和部署顺序见 [仓库集成说明](AX650/GC/docs/仓库集成说明.md)。
