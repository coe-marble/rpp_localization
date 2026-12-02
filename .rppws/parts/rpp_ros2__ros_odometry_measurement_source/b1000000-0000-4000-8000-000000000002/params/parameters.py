# Logical channels of one sensor share the topic and ROS decoding options.
class ComponentParameters:
    parameter_prefix = "measurement_sources.odometry"
    channel = "twist"
    topic = "odometry/input"
