# What the sensors of the robot say, five hundred times a second. The joints come in the order of /joint_states.
std_msgs/Header header             # the simulated time of the measurement
geometry_msgs/Pose base_pose       # base_link in the world
geometry_msgs/Twist base_twist     # of base_link, along its own axes
float64[] position                 # [rad]
float64[] velocity                 # [rad/s]
geometry_msgs/Wrench left_foot     # what the floor does to the foot: world axes, moment about the world origin
geometry_msgs/Wrench right_foot
