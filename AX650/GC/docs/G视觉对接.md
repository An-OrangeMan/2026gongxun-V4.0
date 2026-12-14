# 与本仓库 G 的视觉对接

视觉位于 `AX650/GC/`，部署到 `/root/GC/`；现有导航/底盘工程位于 `AX650/rescue_ws/`，部署到 `/root/G/rescue_ws/`。本次直接合并已有的 `rescue_match.py`、`gc_link.py`、`chassis_serial.py`，没有在视觉目录创建第二份适配脚本。

`match.launch.py` 已从共享 `vision.yaml` 读取相机序列号和 `camera.exposure_us`，所以新配置自动请求 20000 μs。比赛入口同时加载 GC 视觉包和原 G 导航；串口始终由 G 独占。不要另开 GC 的 `gc_mcu_bridge`、`gc_chassis_manager` 或完整 `rescue.launch.py`。

G 发布 `/mission/context`，视觉 auto 按阶段选择 materials、docking、verify_first_green 或 idle。G 等待正确模式且采图时间晚于模式切换的新观测，等待期间输出零速，保留硬件故障、比赛时限和旋转扫掠保护。上下文继续保留 `first_done`、`action`、`action_status`、`action_error` 等原有诊断。

取料结束后导航只到入口前，再由海康 ROI2 横移、ROI3 直行停车；取得新停稳反馈后开爪。首件再核查绿块处于紫框内，未确认则保留下一趟 A；不再等待旧 `/gc/vision/entry` 的外部入区结果。G 的动作服务仍检查 STM32 IMU 就绪与服务就绪，短距离测量的 `Motion.angle_tolerance/timeout_s` 可继续由 `vision_right90.py` 配置。

详细比赛启动、阶段和动作协议见 [MATCH.md](../../rescue_ws/MATCH.md)，纯视觉与标定见 [运行操作流程](运行操作流程.md)。本轮只做代码和离线测试，没有实车运行。
