# 离线性能基线

这两个文件来自 `suyuwangDoge-hub/GC-03` 提交 `3403fcac977ae96eeca22fc06187a44e8cbc070a`，只由 `benchmark_vision.py --baseline-ref 3403fca` 以隔离的 AST/内存端口加载，用来复现性能对比。它们不是 ROS 安装包或部署入口，不要运行或覆盖到工作区。

当前生产代码位于 `../../../ros2_ws/src/`（从工具目录看），实际安装仍使用 `AX650/GC/ros2_ws/src/`。本基线保留旧的全量检测行为，不使用本次亮度和阶段处理。
