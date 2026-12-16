Terminal 1/终端1：ros2 launch mycobot_280_moveit2 demo.launch.py
Terminal 2/终端2：cd ~/tests && python3 sync_real_pi.py
Terminal 3/终端3：cd ~/tests && python3 pick_and_hold.py

cd ~/colcon_ws
colcon build --symlink-install --packages-select my_arm
source install/setup.bash

