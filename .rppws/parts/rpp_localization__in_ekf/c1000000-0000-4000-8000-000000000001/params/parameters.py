# Observation fields must match the configured InertialModel.
_NAMES = ("x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz")
_QUANTITIES = (1, 1, 1, 4, 4, 4, 2, 2, 2)

def _field(index):
    return dict(name="base." + _NAMES[index], kind=2 if 3 <= index < 6 else 1,
                quantity=_QUANTITIES[index], size=1,
                frameId="map" if index < 6 else "base_link",
                childFrameId="base_link", resource="base")

# Every axis subset of the pose and of the linear body velocity.
_LAYOUTS = []
for _group in (tuple(range(6)), tuple(range(6, 9))):
    for _mask in range(1, 1 << len(_group)):
        _LAYOUTS.append(dict(fields=[_field(axis) for bit, axis in enumerate(_group) if _mask & (1 << bit)]))

class ComponentParameters:
    # Variance per second in tangent order: position, body rotation, body
    # velocity, gyro bias, accel bias.
    process_noise_density = [
        2.5e-3, 2.5e-3, 2.5e-3, 2.5e-5, 2.5e-5, 2.5e-5, 1e-2, 1e-2, 1e-2,
        1e-10, 1e-10, 1e-10, 1e-8, 1e-8, 1e-8,
    ]
    # Position, quaternion xyzw, body velocity, gyro bias, accel bias.
    initial_state = [0.0] * 6 + [1.0] + [0.0] * 9
    initial_covariance = [
        1.0, 1.0, 1.0, 0.1, 0.1, 10.0, 1.0, 1.0, 1.0,
        1e-4, 1e-4, 1e-4, 1e-2, 1e-2, 1e-2,
    ]
    measurements = _LAYOUTS
    mahalanobis_thresholds = []
    history_capacity = 512
    replay_noise_policy = "constant_rate"
