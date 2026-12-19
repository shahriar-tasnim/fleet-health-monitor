In-process stand-ins for the parts of ROS 2 the fleet nodes use (`rclpy` nodes, timers,
topics, services and parameters; the message types; `ament_index_python`). Only
`fleet_fastsim.run` puts this folder on `sys.path`, ahead of any real ROS install, so the
real fleet code runs unchanged on a simulated clock. Nothing here is imported otherwise.
