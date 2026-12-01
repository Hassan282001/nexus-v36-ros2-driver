"""linak_steering: ROS 2 driver for the Nexus V3 wheel system.

driver/    CAN driver core: Sevcon wheel drives, LINAK actuators (no ROS imports)
vehicle/   kinematics, drive modes, limits, odometry (no ROS imports)
driver_node.py           ROS 2 node 'wheel_driver'
vehicle_control_node.py  ROS 2 node 'vehicle_control'
"""
