"""Translate the existing bag cases into equivalent adapter configurations."""

import json
from pathlib import Path
import shutil

import yaml

from rpp_plugin_registrator import plugin_id_from_name


def _number(value):
    if isinstance(value, list):
        return [_number(item) for item in value]
    if isinstance(value, str):
        try:
            return float(value)
        except ValueError:
            return value
    return value


def upstream_parameters(bag: str, filter_type: str) -> tuple[dict, dict]:
    path = Path(__file__).resolve().parent / "config" / f"test_{filter_type}_localization_node_bag{bag[-1]}.yaml"
    sections = yaml.safe_load(path.read_text())
    filter_parameters = next(v for k, v in sections.items() if k.endswith(f"_{filter_type}"))
    pose_parameters = next(v for k, v in sections.items() if k.endswith("_pose"))
    return ({key: _number(value) for key, value in filter_parameters["ros__parameters"].items()},
            pose_parameters["ros__parameters"])


def inertial_axes(odometry: list) -> tuple[list, list]:
    """InEKF sensors: odometry body velocity and height if fused upstream, IMU attitude, rates and acceleration."""
    odometry_axes = [False] * 15
    for axis in (6, 7, 8):
        odometry_axes[axis] = True
    odometry_axes[2] = bool(odometry[2])
    imu_axes = [False] * 3 + [True] * 3 + [False] * 3 + [True] * 6
    return odometry_axes, imu_axes


def workspace(installed_share: Path, destination: Path, upstream: dict, *, replay: bool,
              inertial: bool = False) -> str:
    """Use temporary parameters; leave installed/source workspaces untouched."""
    odometry = upstream.get("odom0_config", [False] * 15)
    imu = upstream.get("imu0_config", [False] * 15)
    if len(odometry) != 15 or len(imu) != 15:
        raise ValueError("Bag sensor configurations must have fifteen axes")
    if inertial:
        odometry, imu = inertial_axes(odometry)
    for prefix in ("odom", "imu", "pose", "twist"):
        if any(key.startswith(prefix) and key[len(prefix):].isdigit() and key != prefix + "0"
               for key in upstream):
            raise ValueError("Add an explicit mapping before benchmarking additional sensor topics")
    for key in ("use_control", "imu0_differential", "imu0_relative"):
        if upstream.get(key, False):
            raise ValueError(f"The existing bag profiles do not implement {key}")

    # Symlink installs can retain dangling entries from profiles moved between
    # plugin folders. Required profiles are checked explicitly before launch.
    shutil.copytree(installed_share / ".rppws", destination / ".rppws",
                    ignore_dangling_symlinks=True)
    world = upstream.get("world_frame", upstream.get("odom_frame", "odom"))
    body = upstream.get("base_link_frame", "base_link")
    two_d = upstream.get("two_d_mode", False)
    for description in (destination / ".rppws/parts").rglob("description.json"):
        plugin = json.loads(description.read_text()).get("PluginName", "")
        path = description.parent / "params/parameters.py"
        if not path.is_file():
            continue
        overrides = {}
        if plugin.endswith("::Ukf"):
            overrides.update({name: upstream[name] for name in ("alpha", "kappa", "beta") if name in upstream})
        if plugin in ("rpp_localization::NavigationModel", "rpp_localization::InertialModel"):
            overrides.update(world_frame=world, body_frame=body)
        if plugin.startswith("rpp_ros2::") and plugin.endswith("MeasurementSource"):
            overrides.update(world_frame=world, body_frame=body, two_d_mode=two_d)
        if plugin == "rpp_ros2::RosOdometryMeasurementSource":
            overrides.update(
                axes=odometry,
                relative=upstream.get("odom0_relative", False),
                differential=upstream.get("odom0_differential", False),
            )
        if plugin == "rpp_ros2::RosImuMeasurementSource":
            overrides.update(
                axes=imu, imu_world_frame=world,
                # The InEKF integrates specific force, gravity included.
                remove_gravity=not inertial and upstream.get("imu0_remove_gravitational_acceleration", False),
            )
        if plugin.endswith("::InEkf"):
            overrides["history_capacity"] = 512 if replay else 0
        if plugin.endswith(("::Ekf", "::Ukf")):
            # History lives in the persisted plugin profile; zero also disables the spare.
            overrides["history_capacity"] = 512 if replay else 0
            for source, target in (
                ("process_noise_covariance", "process_noise_density"),
                ("initial_estimate_covariance", "initial_covariance"),
                ("initial_state", "initial_state"),
            ):
                if source in upstream:
                    overrides[target] = upstream[source]
        text = path.read_text()
        if plugin.endswith(("::Ekf", "::Ukf", "::InEkf")):
            # The sample measurement fields declare literal map/base_link frames.
            # Match both the model and observation descriptors to the bag case.
            text += (
                "\nfor _layout in getattr(ComponentParameters, 'measurements', []):\n"
                "    for _field in _layout['fields']:\n"
                f"        _field['frameId'] = {world!r} if _field['quantity'] in (1, 4) else {body!r}\n"
                f"        _field['childFrameId'] = {body!r}\n"
            )
        for key, value in overrides.items():
            text += f"\nComponentParameters.{key} = {value!r}\n"
        path.write_text(text)
    return str(destination)


def validate_workspace(rpp_workspace: str, script_name: str, configuration: str) -> None:
    """Check the same plugin/id lookup as RPP before starting ROS processes."""
    root = Path(rpp_workspace) / ".rppws"
    script = root / "script_descriptions" / f"{script_name}.json"
    description = json.loads(script.read_text())
    for components in description["Configurations"][configuration]["Components"].values():
        for component in components:
            path = root / "parts" / plugin_id_from_name(component["PluginName"]) / component["Id"]
            record = path / "description.json"
            if not record.is_file():
                raise RuntimeError(
                    f"Installed localization profile is missing at {path}. "
                    "Rebuild rpp_localization and source install/setup.bash before retrying.")
            actual = json.loads(record.read_text())
            if actual["Id"] != component["Id"] or actual["PluginName"] != component["PluginName"]:
                raise RuntimeError(f"Localization profile identity mismatch at {path}")


def localization_parameters(upstream: dict, rpp_workspace: str, filter_type: str) -> dict:
    """Translate the ROS clock, scheduling, and transport settings."""
    frequency = upstream.get("frequency", 30.0)
    inertial = filter_type == "inekf"
    extra = {"input_sources": ["ImuAngularVelocity", "ImuAcceleration"],
             "predict_on_input": True} if inertial else {}
    return extra | {
        "use_sim_time": upstream.get("use_sim_time", True),
        "script_library": "rpp_localization", "script_name": "navigation_estimation",
        "configuration": filter_type + ("_2d" if upstream.get("two_d_mode", False) and not inertial else ""),
        "rpp_workspace": rpp_workspace,
        "activate_on_start": True, "expose_navigation_topics": True,
        "frequency": frequency, "publish_frequency": frequency,
        "queue_capacity": 128,
        "predict_to_current_time": upstream.get("predict_to_current_time", False),
        "sensor_timeout": upstream.get("sensor_timeout", 1.0 / frequency),
        "navigation.two_d_mode": upstream.get("two_d_mode", False),
        "measurement_sources.odometry.topic": upstream.get("odom0", ""),
        "measurement_sources.imu.topic": upstream.get("imu0", ""),
        "measurement_sources.odometry.queue_size": upstream.get("odom0_queue_size", 10),
        "measurement_sources.imu.queue_size": upstream.get("imu0_queue_size", 10),
        "measurement_sources.pose.topic": "", "measurement_sources.twist.topic": "",
        "navigation.publish_tf": False, "navigation.publish_acceleration": False,
        "navigation.publish_control_state": False,
    }
