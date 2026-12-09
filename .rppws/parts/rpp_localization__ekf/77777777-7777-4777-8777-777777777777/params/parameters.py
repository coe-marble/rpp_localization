# Coordinates and frames must match the configured NavigationModel.
_NAMES = ("x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "vroll", "vpitch", "vyaw", "ax", "ay", "az")
_QUANTITIES = (1, 1, 1, 4, 4, 4, 2, 2, 2, 5, 5, 5, 3, 3, 3)

def _field(index):
    return dict(name="base." + _NAMES[index], kind=2 if 3 <= index < 6 else 1,
                quantity=_QUANTITIES[index], size=1,
                frameId="map" if index < 6 else "base_link",
                childFrameId="base_link", resource="base")

# Prepare valid-axis subsets once. A missing axis never becomes a synthetic
# observation, and covariance cross terms for the retained axes stay intact.
_FORCED = {2, 3, 4, 8, 9, 10, 14}
_SEEN = set()
_LAYOUTS = []
for _group in (tuple(range(6)), tuple(range(6, 12)), tuple(range(12, 15))):
    for _mask in range(1, 1 << len(_group)):
        _axes = tuple(sorted(_FORCED | {axis for bit, axis in enumerate(_group) if _mask & (1 << bit)}))
        if _axes not in _SEEN:
            _SEEN.add(_axes)
            _LAYOUTS.append(dict(fields=[_field(axis) for axis in _axes]))

class ComponentParameters:
    process_noise_density = [
        0.05, 0.05, 0.06, 0.03, 0.03, 0.06, 0.025, 0.025, 0.04,
        0.01, 0.01, 0.02, 0.01, 0.01, 0.015,
    ]
    measurements = _LAYOUTS
    mahalanobis_thresholds = []
    history_capacity = 512
    # ROS automatic prediction supplies a frozen continuous density per interval.
    replay_noise_policy = "constant_rate"
