import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/robot/find_job/ROS2_learning/ros_ws/chapt7_ws/install/autopatrol_robot'
