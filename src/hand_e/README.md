ros2 launch robotiq_api_wrapper hande_driver.launch.py
# look for: "Virtual serial port created", "Connected", "Hand-E successfully activated"
ros2 action send_goal /robotiq_grip_action gripper_action/action/GripperAction "{desired_position: 255, desired_speed: 10, desired_force: 10}"   # close
ros2 action send_goal /robotiq_grip_action gripper_action/action/GripperAction "{desired_position: 0, desired_speed: 10, desired_force: 10}"     # open
# without a robot:
ros2 launch robotiq_api_wrapper hande_driver.launch.py use_fake_hardware:=true