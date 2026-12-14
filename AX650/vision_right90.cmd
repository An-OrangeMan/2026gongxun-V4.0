@echo off
ssh.exe -T -o ConnectTimeout=6 -o HostKeyAlias=172.20.10.14 -o StrictHostKeyChecking=yes root@172.20.10.11 "cd /root/G/rescue_ws/src/rescue_navigation/scripts && source /opt/ros/humble/setup.bash && source /root/GC/ros2_ws/install/local_setup.bash && export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=117 && python3 -B -u -" < "%~dp0rescue_ws\src\rescue_navigation\scripts\vision_right90.py"
