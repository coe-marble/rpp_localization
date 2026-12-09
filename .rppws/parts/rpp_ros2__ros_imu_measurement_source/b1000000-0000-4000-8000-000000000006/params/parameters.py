# Logical channels of one sensor share the topic and queue settings.
class ComponentParameters:
    parameter_prefix = "measurement_sources.imu"
    channel = "angular_velocity"
    topic = "imu/data"
