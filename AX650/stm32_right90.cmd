@echo off
ssh.exe -T -o ConnectTimeout=6 -o HostKeyAlias=172.20.10.14 -o StrictHostKeyChecking=yes root@172.20.10.11 "cd /root/G/rescue_ws/src/rescue_navigation/scripts && source /opt/ros/humble/setup.bash && python3 -B -u - -90" < "%~dp0rescue_ws\src\rescue_navigation\scripts\turn_yaw.py"
