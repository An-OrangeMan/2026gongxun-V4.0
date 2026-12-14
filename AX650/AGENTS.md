# 27 工创上位机工程

- 以上位机主目录 C:/Users/31397/Desktop/27工创/AX650 为准。源码、参数、地图和命令文档直接在这个目录更新。
- 板上的 /root/G/rescue_ws 对应这里的 rescue_ws。板上的 /root/G/ros2_ws 是 N10P 雷达驱动工程，连接后单独同步到这里的 ros2_ws。每次通过 SSH 更新板上工程时，同一轮更新桌面对应文件。重新连接后先比对板端新增文件和两边的变更，再合并。
- 下位机工程在 C:/Users/31397/Desktop/27工创/2026gongxun-V3.0。串口协议以 docs/上位机接口说明.md 和 Project/2026gongxun/Application/navigation.h 为参考，并和固件实际收发逻辑核对。