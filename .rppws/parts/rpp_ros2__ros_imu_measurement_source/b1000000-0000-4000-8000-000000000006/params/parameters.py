# Logical channels of one sensor share the topic and ROS decoding options.
class ComponentParameters:
    parameter_prefix = "measurement_sources.imu"
    channel = "angular_velocity"
    topic = "imu/data"
