# Logical channels of one sensor share the topic and ROS decoding options.
class ComponentParameters:
    parameter_prefix = "measurement_sources.imu"
    channel = "linear_acceleration"
    topic = "imu/data"
