rpp_localization
================

Runtime-sized state estimation through `rpp_interfaces::Estimator` and
`rpp_interfaces::Model`. The default ROS entrypoints execute the estimator on a
separate numerical thread. Configured `SignalSource` plugins supply sensor
data. An optional navigation interface publishes `odometry/filtered`, TF, and a
state projection for control.

Composition
-----------

```text
ROS executor                         Numerical worker
sensor conversion, TF                GenericLocalizationScript / SignalRouter
lifecycle, reset, publication  <-->     Estimator (owns state, P, time, replay)
         prepared SPSC queues            Model (evaluates state and input)
```

The script and generic ROS node get state, input, and observation layouts from
the selected estimator. They contain no EKF/UKF selection or fixed state width.
`Ekf` and `Ukf` are initial implementations. Gaussian filters
can reuse `SharedEstimatorBase` by supplying a core factory and capability
requirements. Other families can implement `Estimator` directly.

Generic Eigen matrix sizes bind during configuration. Posterior and candidate
storage, per-observation correction workspaces, decompositions, sigma points,
wire buffers, queues, and replay checkpoints are prepared before execution.
The navigation model keeps its concrete 15-coordinate physics internally; the
filters accept other model dimensions. Current Gaussian cores support Euclidean
and scalar-angle coordinates. Quaternion or other manifold Gaussian filtering
requires a different core; the ROS transport already distinguishes stored and
tangent covariance dimensions.

Small matrix products retain Eigen's normal kernels. Larger products use bounded
fixed-size tiles; large gain solves use prepared vector solves and large UKF
Cholesky uses existing storage directly, avoiding hidden packing allocations.
Their throughput still needs measurement on the target system.

The worker performs native guarded estimator/model calls. RPC adapters are
available for external communication; RPC components are rejected inside the
numerical chain. ROS decoding, allocations for messages, TF, publication,
lifecycle, and initialization run on the executor. Reconfiguration pauses the
worker and rebuilds its storage and routes. Use a `SingleThreadedExecutor` for
this node, as the supplied executables do.

Queues have fixed capacities. Full ingress returns `codeBudgetExceeded`;
publication can drop snapshots while estimation continues. Shared interface
snapshots use three prepared slots; retaining every slot returns
`codeBudgetExceeded` until a view is released. Set `history_capacity=0` in the
estimator's RPP parameters to disable replay and its checkpoint-copy cost.

Shared ROS definitions
----------------------

Messages, services, and actions belong to
[coe-marble/rpp_ros_interfaces](https://github.com/coe-marble/rpp_ros_interfaces).
Sources are grouped under `common`, `control`, and `estimation` folders;
generated types use the usual `rpp_ros_interfaces::msg`, `srv`, and `action`
namespaces. Control consumers now use that package as well.

Measurements enter through `SignalSource` plugins; the node schedules
prediction internally. The generic adapter exposes:

| Topic/service | Type and meaning |
| --- | --- |
| `/<namespace>/rpp_layout` | Retained `ScriptGraph` with the script's revision, boundary ports, component ports, and prepared measurement bindings |
| `~/input` | `EstimatorInput`: latest prepared input and its acquisition/slew times |
| `~/estimate` | `EstimatorEstimate`: state and row-major tangent covariance in declared estimator order |
| `~/state` | Resource-grouped `NumericSample` stream with advertised field order. Enabled by default; set `publish_numeric_state=false` to omit the topic and its layout entries. |
| `<runtime-prefix>/runtime_metrics` | Retained timing `NumericSample` stream, enabled by `benchmark.enabled` |
| `~/status` | `EstimatorStatus` |
| `~/reset` | `ResetEstimate`, full posterior reset while the worker is paused |
| `~/enable` | `std_srvs/SetBool`, execution and estimator lifecycle |

The script's `estimator` list can contain multiple named estimators. Their state
fields must be disjoint within the script. `~/estimate` publishes one state row
in configured estimator order and one block-diagonal covariance. Initial, reset
and process covariance use that same order and require zero cross-estimator
blocks. Existing exclusive estimator slots retain their selected estimator
behavior.

An EKF or UKF can itself contain a `List[rpp_interfaces::Model]` in its `model`
slot. Its models can read overlapping state fields, but a prediction field has
one writer. Predictions use a common prior state and update their respective
subspaces of one joint posterior. An estimator retains covariance between its
own models. With no explicit measurement layouts, each model contributes its
own observation layout as a measurement port.

At the root namespace, the layout topic is `/rpp_layout`. Select the message
whose `source` matches the namespace-qualified RPP runtime name.

RPP slot-management services remain available through `rpp_ros2`. Resource
interface names keep their field order and meaning throughout the node's
lifetime; incompatible redefinitions fail during preparation. Use the current
layout revision on ingress. Invalid shapes are rejected. Future measurements
keep their original timestamps and wait in the bounded ingress queue until the
regular node update reaches that time. Prediction and input timestamps must not
be in the future.
Each estimator's RPP `process_noise_density` is multiplied by elapsed seconds
for automatic prediction.

Navigation interface
--------------------

`expose_navigation_topics=true` attaches `NavigationInterface`. It binds roles
by resource, physical quantity, coordinate kind, axis, and frame. It accepts
planar or spatial state layouts with additional unrelated state coordinates.
Pose fields declare the world and body frames; velocity/acceleration fields use
the body frame. The supplied model examples use `map`, `base_link`, and resource
`base`. Set model and measurement metadata together in the RPP workspace.

Frame names are used directly: the model, observation layouts and sensor sources
must agree. Launch resolves namespaced frames before passing them into the
configuration. The ROS node supplies its namespace when building the script;
parameter files use `rpp_common.parameter_helpers.append_namespace()`. Odometry,
acceleration, TF and pose resets use the model's frames.

`slot_manager_logger_name` selects the logger for component lifecycle messages,
including nested components and later slot operations. Its executable defaults
are `ekf_SM` for `ekf_node`, `ukf_SM` for `ukf_node` and `estimator_SM` otherwise.

Sensor subscriptions belong to concrete plugins in `rpp_ros2`, rather than this
navigation interface. The `navigation_estimation` workspace loads
`RosOdometryMeasurementSource`, `RosPoseWithCovarianceStampedMeasurementSource`,
`RosTwistWithCovarianceStampedMeasurementSource`, and `RosImuMeasurementSource` into its
`signal_source` list slot. They work with navigation output disabled too.
Localization matches each source's advertised fields, units, coordinate kinds,
and frames to compatible estimator ports, then prepares value and
tangent-covariance routes.

The ROS node can override a subscription's topic and queue size through
`measurement_sources.<sensor>.topic` and `measurement_sources.<sensor>.queue_size`.
An empty topic disables the subscription. Set the axes, frames, resource, and
decoding options in the measurement source's RPP component configuration. The
fifteen axes are position x/y/z, roll/pitch/yaw, linear velocity x/y/z, angular
velocity x/y/z, and linear acceleration x/y/z. Source layouts must match the
model and estimator observations.

Odometry pose/twist and IMU orientation/angular-velocity/acceleration are separate
logical source components. Channels with the same decoding configuration share
one ROS subscription. Each advertises a fixed layout: a sample must contain all
of that channel's selected coordinates. Missing IMU orientation does not discard
valid gyro or acceleration channels. The adapters retain covariance cross terms,
TF/lever-arm correction, relative/differential poses, optional gravity removal,
and planar constraints. Off-center IMU acceleration waits for gyro history.

Conversion runs on the shared ROS executor. Native reads return retained views
of prepared bounded storage; full queues or retained slots do not cause growth.
Localization reads sources on its ROS executor and sorts their numeric samples
by acquisition time before handing them to the numerical worker. Future samples
wait in that same queue until due, without per-source timers. `set_pose`, reset,
and backward clock jumps discard queued samples and reset preprocessing history.
Publication follows the ROS clock, including bag playback speed. With automatic
prediction disabled, a positive `sensor_timeout` enables prediction during gaps;
zero disables that fallback.

Outputs are `odometry/filtered`, optional `accel/filtered`, and optional
world-to-body TF. Corrected duplicate timestamps publish only when
`navigation.permit_corrected_publication=true`.

`navigation.publish_control_state=true` additionally publishes
`~/navigation/state` (`NumericSample`) and advertises it on the shared
layout topic. This explicit projection matches the shared
`get_navigation_state(resource, dimensions)` layout used by control:

- 2D: position x/y, yaw, body velocity x/y, body yaw rate (6 values).
- 3D: position x/y/z, quaternion x/y/z/w, body linear/angular velocity (13 values).

Remap that state topic into the control state ingress. The full estimator state
on `~/state` retains its own advertised meaning.

`navigation_estimation` configurations include `ekf`, `ukf`, `ekf_2d`, `ukf_2d`,
`ekf_control`, and `ukf_control`. They are workspace examples, not a node-side
filter whitelist. Planar examples preconfigure the required constrained
observation subsets; control examples enable the model's prepared nine-value
control layout. Set `navigation.use_control=true` and choose control axes,
acceleration/deceleration gains and limits to use `cmd_vel`. Optional dynamic
noise applies speed scaling as S Q Sᵀ, preserving cross terms.

Bounded late-measurement replay
-------------------------------

The estimator prepares a bounded event ring and a separate transactional replay
tail. Checkpoints preserve algorithm-specific history, including UKF retained
sigma points. Stale observations replay the affected suffix; failures or gated
new late observations restore the original posterior. Events older than the
retained anchor return `codeStaleInput`.

The ROS node defaults to `replay_execution: ros`, which requires estimators
that derive from `SharedEstimatorBase`. The base class owns an
idle second estimator/model instance, while the script and SignalRouter remain
single. A late sample transfers a checkpoint and retained history to that spare;
the live worker continues, mirroring subsequent operations into a prepared queue.
The ROS executor replays and catches up, then the worker swaps estimator roles
at a matching event sequence. Lifecycle changes quiesce both owners and cancel
pending work. `replay_execution: worker` keeps replay inline in one estimator.
An adopted estimate is published even if simulated time stops; ordinary periodic
publication retains its ROS-time frequency. `history_capacity=0` disables both
history and spare construction. Known-stale samples do not start replay, and
stale samples encountered during replay do not discard earlier repaired updates.
See the [bag benchmark guide](test/robot_localization_parity/README.md#replay-execution-and-role-switching)
for capacity limits, cancellation behavior and timing both execution threads.

The default `replay_noise_policy=reject_split` rejects corrections requiring a
split of an arbitrary discrete Q. Navigation profiles explicitly select
`constant_rate`: a split scales Q by the interval fraction. Inputs and noise
density remain frozen at the values recorded for each original prediction
interval. Replay does not recompute closed-loop control or state-dependent noise
under the corrected trajectory. Use a model-specific replay policy if that is
required by an application.

UKF defaults to retained-sigma correction: it uses propagated sigma points and
their predicted observation covariance. `legacy_ukf_correction=false`
selects the innovation-covariance policy. Filter settings, measurement layouts,
gating thresholds, and model control layout belong to RPP component parameters.

EKF and UKF accept live changes to `mahalanobis_thresholds`. Provide one finite,
nonnegative threshold per measurement port, or an empty list to disable gating.
The slot manager logs accepted values. A gate change keeps the current posterior,
cancels any pending replay, and starts a fresh history at the current estimate.

Set `process_noise_density` and `initial_covariance` in each estimator's RPP
`params/parameters.py`. Each accepts a diagonal or a row-major square matrix
in that estimator's state tangent order. An empty value selects a zero noise
density or a `1e-9` initial diagonal, respectively. The script combines
independent estimator matrices as diagonal blocks. Explicit prediction
requests still supply Q for that prediction, and a reset request can supply
its own initial covariance.

Set `measurement_covariance_override` in a ROS measurement source's RPP
parameters to replace the sensor covariance for decoded observations. It
accepts a diagonal or row-major matrix in the source's emitted tangent order.
An empty value uses the sensor covariance, or the source's configured
`covariance` for message types without covariance. Synthetic planar
constraints retain their existing variance. These matrix settings are
read-only at runtime. The filter maintains the posterior covariance P, and
the configured model supplies the linearizations used by the EKF.

Build and run with colcon
-------------------------

From the ROS workspace root, with RPP and its C++ runtime installed, register
the source libraries on first use:

```sh
source /opt/ros/lyrical/setup.bash
source install/setup.bash
rpp library register src/rpp_dev/src/rpp_interfaces --link
rpp library register src/rpp_libraries/rpp_localization --link
colcon build --packages-select rpp_interfaces rpp_localization --cmake-args \
  -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch rpp_localization localization.launch.py
```

For already registered libraries, use `rpp library refresh rpp_localization --jobs 4`
after changing plugin code. Refresh shared interface dependencies first when
their schemas or headers change. Rebuilding the ROS node and refreshing its
registered plugins are separate operations.

Select a configured estimator or navigation variant with:

```sh
ros2 launch rpp_localization localization.launch.py configuration:=ukf
ros2 launch rpp_localization localization.launch.py configuration:=ekf_2d
ros2 launch rpp_localization localization.launch.py configuration:=ekf_control
```

Launch arguments also accept `params_file` and `rpp_workspace`. Start from
`params/navigation.yaml` for navigation or `params/estimator.yaml` for numeric
messages only. `estimator_script_node` and `localization_node` run the generic
adapter. `ekf_node`, `ukf_node`, `ekf.launch.py`, and `ukf.launch.py`
select the corresponding navigation configuration. Startup
`activate_on_start` defaults to true.

Set `initial_state`, `initial_covariance`, and `process_noise_density` in
each estimator's RPP component configuration. Set measurement covariance in
the measurement source component configuration. ROS parameters
`initialize_from_measurement`, `predict_to_current_time`, `sensor_timeout`,
and `input_timeout_sec` configure node initialization and prediction timing.
`input_sources` lists signal source components whose samples replace the
estimator input instead of correcting a measurement port, for example an IMU
that drives prediction. The source must provide every input field.
The ROS `navigation.*` parameters configure the resource, planar mode,
control and process-noise policies, timeout, gains, and limits. The navigation
launch files default to planar mode for `ekf_2d` and `ukf_2d`, and enable the
control input for `ekf_control` and `ukf_control`. The `two_d_mode` and
`use_control` launch arguments can override these defaults.

The `inekf` configuration runs `InEkf`, a right-invariant EKF, with
`InertialModel`. Its state is position, a quaternion attitude, body velocity
and the IMU biases. The IMU drives prediction: list its angular velocity and
acceleration sources in `input_sources`, set `predict_on_input` to true, and
keep gravity in the acceleration. Position, roll/pitch/yaw and body velocity
correct it. `process_noise_density` is in the order position, body rotation,
body velocity, gyro bias and accel bias, and `gravity` of the estimator must
match the model.

The library registers `NavigationModel`, `InertialModel`, `Ekf`, `Ukf`, and
`InEkf`. Its plugin
contracts come from `rpp_interfaces`; it declares no
local plugin types. Numerical consumers link `rpp_localization::numerics`
without the ROS library.

Tests and measurements
-----------------------

`BUILD_TESTING` enables generic numerical, cross-translation-unit, and Python
parity-metric tests. The Python cases check interpolation, angular wrapping,
missing overlap, summaries, and GNSS alignment without starting ROS.
`RPP_LOCALIZATION_ENABLE_PLUGIN_TESTS` adds registered estimator/model and
threaded ROS node tests. The source library must be registered before building
those targets.

`RPP_LOCALIZATION_ENABLE_ROSBAG_INTEGRATION_TESTS` adds a generic-node navigation
bag test. `RPP_LOCALIZATION_ENABLE_BAG_BENCHMARKS` compares the generic stack
with robot_localization on the six EKF/UKF bag cases.
Set the startup ROS parameter `benchmark.enabled` to `true` for timing and
numerical counters. The default is `false`. This setting also configures the
registered EKF and UKF components used by the ROS script.

With benchmarking enabled, open `runtime_metrics` under **Outputs** in
Vizanti's Layout Inspector. The retained stream publishes about once a second
with wall and thread CPU timing for estimation, prediction, correction, and
executor replay, plus queue wait and batch budget counters. Timing values use
milliseconds. Replay on the numerical worker is included in worker processing
timings. Use `~/benchmark_stats` for the detailed JSON snapshot, numerical
counters, and optional allocation data.
`RPP_LOCALIZATION_ENABLE_BENCHMARK_METRICS` builds the optional Linux worker
allocation tracker used by bag benchmarks.

See [bag benchmark instructions](test/robot_localization_parity/README.md)
for commands, replay settings, CPU/memory columns, and saved trajectory reports.
