#include <gtest/gtest.h>
#include <rpp_localization/ros/estimator_script_node.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rpp_ros_interfaces/msg/script_graph.hpp>
#include <rpp_ros2/srv/reload_component.hpp>
#include <rcl/time.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <mutex>
#include <thread>

namespace
{
using namespace std::chrono_literals;
namespace c = rpp_interfaces::contract;

class EstimatorNodeTest : public ::testing::Test
{
protected:
  std::string pose_x_workspace()
  {
    if (!workspace_.empty()) {return workspace_.string();}
    namespace fs = std::filesystem;
    workspace_ = fs::temp_directory_path() /
      ("rpp_localization_ros_test_" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(workspace_);
    const auto description_root = workspace_ / ".rppws";
    fs::copy(fs::path(RPP_LOCALIZATION_SOURCE_DIR) / ".rppws", description_root,
      fs::copy_options::recursive);
    const auto path = description_root / "parts" /
      "rpp_ros2__ros_pose_with_covariance_stamped_measurement_source" /
      "b1000000-0000-4000-8000-000000000003" / "params/parameters.py";
    std::ofstream output(path, std::ios::app);
    output << "\nComponentParameters.axes = [True] + [False] * 14\n";
    return workspace_.string();
  }

private:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override
  {
    rclcpp::shutdown();
    if (!workspace_.empty()) {
      std::error_code ignored;
      std::filesystem::remove_all(workspace_, ignored);
    }
  }

  std::filesystem::path workspace_;
};

TEST_F(EstimatorNodeTest, ReplayCatchesUpAndPublishesTheAdoptedStateAfterSimulationTimeStops)
{
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"rpp_workspace", std::string(RPP_LOCALIZATION_SOURCE_DIR)},
        {"script_name", std::string("localization_generic")}, {"configuration", configuration},
        {"use_sim_time", true}, {"replay_execution", std::string("ros")},
        {"predict_to_current_time", false}, {"expose_navigation_topics", false},
        {"frequency", 200.0}, {"publish_frequency", 100.0}});
    auto estimator = std::make_shared<rpp_localization::EstimatorScriptNode>(options);
    auto peer = std::make_shared<rclcpp::Node>("replay_clock_test_peer");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(estimator); executor.add_node(peer);
    using Estimate = rpp_ros_interfaces::msg::EstimatorEstimate;
    std::optional<Estimate> estimate;
    auto subscription = peer->create_subscription<Estimate>("/estimator_script/estimate", 10,
      [&](Estimate::ConstSharedPtr value) {estimate = *value;});
    ASSERT_TRUE(estimator->get_clock()->ros_time_is_active());
    std::int64_t clock = 2'000'000'000;
    const auto set_time = [&] {
      std::lock_guard<std::mutex> lock(estimator->get_clock()->get_clock_mutex());
      EXPECT_EQ(rcl_set_ros_time_override(estimator->get_clock()->get_clock_handle(), clock), RCL_RET_OK);
    };
    const auto spin_until = [&](const std::function<bool()>& ready, bool advance_clock) {
      const auto end = std::chrono::steady_clock::now() + 10s;
      while (!ready() && std::chrono::steady_clock::now() < end) {
        if (advance_clock) {clock += 10'000'000; set_time();}
        executor.spin_some(); std::this_thread::sleep_for(5ms);
      }
      return ready();
    };
    set_time();
    const std::vector<double> empty, q(225, 0.0);
    ASSERT_EQ(estimator->submit_prediction(empty, q, 1'000'000'000, 1'000'000'000, 0), c::CODE_OK);
    ASSERT_TRUE(spin_until([&] {return estimate && estimate->stamp.sec == 1;}, true));
    ASSERT_EQ(estimator->submit_prediction(empty, q, 2'000'000'000, 1'000'000'000, 0), c::CODE_OK);
    ASSERT_TRUE(spin_until([&] {return estimate && estimate->stamp.sec == 2;}, true));
    ASSERT_EQ(estimate->state.size(), 15u); EXPECT_NEAR(estimate->state[0], 0.0, 1e-8);
    std::vector<double> measurement(15, 0.0), r(225, 0.0);
    measurement[0] = 1.0;
    for (std::size_t axis = 0; axis < 15; ++axis) {
      r[axis * 15 + axis] = 1e-9;
    }
    const auto frozen_clock = estimator->now().nanoseconds();
    ASSERT_EQ(estimator->submit_measurement(0, measurement, r, 1'000'000'000), c::CODE_OK);
    ASSERT_TRUE(spin_until([&] {return estimate && estimate->layout_revision == estimator->layout_revision() &&
      estimate->state[0] > 0.01;}, false));
    EXPECT_EQ(estimator->now().nanoseconds(), frozen_clock);
    EXPECT_EQ(estimate->stamp.sec, 2); EXPECT_EQ(estimate->stamp.nanosec, 0u);
    const auto revision = estimator->layout_revision();
    auto reload = peer->create_client<rpp_ros2::srv::ReloadComponent>("/estimator_script/estimator/reload");
    ASSERT_TRUE(spin_until([&] {return reload->service_is_ready();}, false));
    auto request = std::make_shared<rpp_ros2::srv::ReloadComponent::Request>();
    request->name = configuration == "ekf" ? "DefaultEkfEstimator" : "DefaultUkfEstimator";
    auto response = reload->async_send_request(request);
    ASSERT_TRUE(spin_until([&] {return response.wait_for(0s) == std::future_status::ready;}, false));
    const auto result = response.get();
    ASSERT_TRUE(result->success) << result->message;
    ASSERT_TRUE(spin_until([&] {return estimator->layout_revision() > revision;}, false));
    estimate.reset();
    ASSERT_EQ(estimator->submit_prediction(empty, q, 2'000'000'000, 1'000'000'000, 0), c::CODE_OK);
    ASSERT_EQ(estimator->submit_measurement(0, measurement, r, 1'000'000'000), c::CODE_OK);
    ASSERT_TRUE(spin_until([&] {return estimate && estimate->layout_revision == estimator->layout_revision() &&
      estimate->state[0] > 0.01;}, false));
    EXPECT_EQ(estimator->now().nanoseconds(), frozen_clock);
    executor.remove_node(estimator); executor.remove_node(peer);
  }
}

TEST_F(EstimatorNodeTest, LayoutShowsBothEstimatorsAndTheirModelChildren)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"rpp_workspace", std::string(RPP_LOCALIZATION_SOURCE_DIR)},
    {"script_name", std::string("localization_generic")},
    {"configuration", std::string("combined")},
    {"expose_navigation_topics", false}
  });
  auto estimator = std::make_shared<rpp_localization::EstimatorScriptNode>(options);
  auto peer = std::make_shared<rclcpp::Node>("layout_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(estimator);
  executor.add_node(peer);
  using ScriptGraph = rpp_ros_interfaces::msg::ScriptGraph;
  ScriptGraph::ConstSharedPtr layout;
  using Estimate = rpp_localization::EstimatorScriptNode::Estimate;
  Estimate::ConstSharedPtr estimate;
  auto subscription = peer->create_subscription<ScriptGraph>(
    "/rpp_layout", rclcpp::QoS(1).transient_local(),
    [&](ScriptGraph::ConstSharedPtr message) {layout = std::move(message);});
  auto estimate_subscription = peer->create_subscription<Estimate>(
    "/estimator_script/estimate", 10,
    [&](Estimate::ConstSharedPtr message) {estimate = std::move(message);});
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!layout && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(layout);
  for (const std::string name : {"DefaultEkfEstimator", "SecondaryUkfEstimator"}) {
    const auto component = std::find_if(
      layout->components.begin(), layout->components.end(), [&](const auto & item) {
        return item.name == name && item.parent_id.empty();
      });
    ASSERT_NE(component, layout->components.end());
    const auto model_count = std::count_if(layout->components.begin(), layout->components.end(),
      [&](const auto & item) {return item.parent_id == component->id;});
    EXPECT_EQ(model_count, name == "SecondaryUkfEstimator" ? 2 : 1);
    const auto output = std::find_if(
      component->ports.begin(), component->ports.end(), [](const auto & item) {
        return item.name == "estimate";
      });
    ASSERT_NE(output, component->ports.end());
    EXPECT_TRUE(output->topic.empty());
  }
  const auto combined_output = std::find_if(
    layout->ports.begin(), layout->ports.end(), [](const auto & item) {
      return item.topic == "/estimator_script/estimate";
    });
  ASSERT_NE(combined_output, layout->ports.end());
  EXPECT_EQ(combined_output->layout.value_count, 45u);
  const auto time = static_cast<std::uint64_t>(estimator->now().nanoseconds());
  ASSERT_EQ(estimator->submit_prediction({}, std::vector<double>(45 * 45, 0.0), time, 0, 0),
    c::CODE_OK);
  const auto estimate_deadline = std::chrono::steady_clock::now() + 10s;
  while (!estimate && std::chrono::steady_clock::now() < estimate_deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(estimate);
  EXPECT_EQ(estimate->state.size(), 45u);
  ASSERT_EQ(estimate->covariance.size(), 45u * 45u);
  EXPECT_DOUBLE_EQ(estimate->covariance[15], 0.0);
  EXPECT_DOUBLE_EQ(estimate->covariance[15 * 45], 0.0);
}

TEST_F(EstimatorNodeTest, WorkerPublishesNavigationAndControlProjectionAndAcceptsReset)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"rpp_workspace", std::string(RPP_LOCALIZATION_SOURCE_DIR)},
      {"script_name", std::string("navigation_estimation")},
      {"configuration", std::string("ekf")},
      {"expose_navigation_topics", true},
      {"navigation.publish_control_state", true},
      {"measurement_sources.odometry.topic", std::string("custom_odometry")},
      {"predict_to_current_time", false},
      {"frequency", 100.0}, {"publish_frequency", 100.0}});
  auto estimator = std::make_shared<rpp_localization::EstimatorScriptNode>(options);
  auto peer = std::make_shared<rclcpp::Node>("estimator_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(estimator); executor.add_node(peer);
  std::optional<nav_msgs::msg::Odometry> odometry;
  std::optional<rpp_ros_interfaces::msg::NumericSample> projection;
  std::optional<rpp_ros_interfaces::msg::ScriptGraph> layout;
  auto estimate_subscription = peer->create_subscription<nav_msgs::msg::Odometry>("odometry/filtered", 10,
    [&](nav_msgs::msg::Odometry::ConstSharedPtr value) {odometry = *value;});
  auto state_subscription = peer->create_subscription<rpp_ros_interfaces::msg::NumericSample>(
    "/estimator_script/navigation/state", 10,
    [&](rpp_ros_interfaces::msg::NumericSample::ConstSharedPtr value) {projection = *value;});
  auto layout_subscription = peer->create_subscription<rpp_ros_interfaces::msg::ScriptGraph>(
    "/rpp_layout", rclcpp::QoS(1).transient_local(),
    [&](rpp_ros_interfaces::msg::ScriptGraph::ConstSharedPtr value) {layout = *value;});
  auto publisher = peer->create_publisher<nav_msgs::msg::Odometry>("custom_odometry", 10);
  const auto spin_until = [&](const std::function<bool()>& ready, const std::function<void()>& send) {
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!ready() && std::chrono::steady_clock::now() < end) {
      send(); executor.spin_some(); std::this_thread::sleep_for(10ms);
    }
    return ready();
  };
  nav_msgs::msg::Odometry measurement;
  measurement.header.frame_id = "map";
  measurement.child_frame_id = "base_link";
  measurement.pose.pose.position.x = 2.0; measurement.pose.pose.position.y = -1.0;
  measurement.pose.pose.orientation.w = 1.0;
  for (std::size_t axis = 0; axis < 6; ++axis) {
    measurement.pose.covariance[axis * 6 + axis] = 0.05;
    measurement.twist.covariance[axis * 6 + axis] = 0.1;
  }
  ASSERT_TRUE(spin_until([&] {return odometry && projection && layout;}, [&] {
    measurement.header.stamp = peer->now(); publisher->publish(measurement);
  }));
  EXPECT_EQ(odometry->header.frame_id, "map");
  EXPECT_EQ(odometry->child_frame_id, "base_link");
  EXPECT_EQ(publisher->get_subscription_count(), 1u);  // Pose/twist channels share ingress.
  EXPECT_NEAR(odometry->pose.pose.position.x, 2.0, 1e-8);
  EXPECT_NEAR(odometry->pose.pose.position.y, -1.0, 1e-8);
  ASSERT_EQ(projection->values.size(), 6u);
  EXPECT_EQ(projection->interface_name, "base");
  EXPECT_NEAR(projection->values[0], 2.0, 1e-8);
  EXPECT_EQ(layout->source, "navigation_estimation");
  EXPECT_EQ(layout->revision, estimator->layout_revision());
  const auto estimator_component = std::find_if(
    layout->components.begin(), layout->components.end(), [](const auto & component) {
      return component.parent_id.empty() && component.plugin == "rpp_localization::Ekf";
    });
  ASSERT_NE(estimator_component, layout->components.end());
  const auto model_component = std::find_if(
    layout->components.begin(), layout->components.end(), [&](const auto & component) {
      return component.parent_id == estimator_component->id &&
             component.name == "DefaultEkfEstimatorModel";
    });
  ASSERT_NE(model_component, layout->components.end());
  EXPECT_EQ(model_component->plugin, "rpp_localization::NavigationModel");
  const auto model_port = [&](const std::string & role) {
      return std::find_if(model_component->ports.begin(), model_component->ports.end(),
               [&](const auto & item) {return item.role == role;});
    };
  const auto model_state = model_port("state");
  const auto model_prediction = model_port("prediction");
  ASSERT_NE(model_state, model_component->ports.end());
  ASSERT_NE(model_prediction, model_component->ports.end());
  EXPECT_EQ(model_state->direction, rpp_ros_interfaces::msg::NumericPort::DIRECTION_INPUT);
  EXPECT_EQ(
    model_prediction->direction, rpp_ros_interfaces::msg::NumericPort::DIRECTION_OUTPUT);
  ASSERT_FALSE(model_prediction->layout.fields.empty());
  for (const auto & predicted : model_prediction->layout.fields) {
    EXPECT_TRUE(std::any_of(model_state->layout.fields.begin(), model_state->layout.fields.end(),
      [&](const auto & field) {return field.name == predicted.name;})) << predicted.name;
  }
  const auto advertised_projection = std::find_if(
    layout->ports.begin(), layout->ports.end(), [](const auto & interface) {
      return interface.topic == "/estimator_script/navigation/state" && interface.name == "base";
    });
  ASSERT_NE(advertised_projection, layout->ports.end());
  ASSERT_EQ(advertised_projection->layout.fields.size(), 4u);
  EXPECT_EQ(advertised_projection->layout.fields[1].name, "base.orientation");
  EXPECT_EQ(advertised_projection->layout.fields[1].coordinate_kind,
      c::COORDINATE_CONTINUOUS_ANGLE);
  EXPECT_EQ(advertised_projection->layout.fields[0].frame_id, "map");
  EXPECT_EQ(advertised_projection->layout.fields[0].child_frame_id, "base_link");
  const auto source_port = std::find_if(
    layout->ports.begin(), layout->ports.end(), [](const auto & port) {
      return port.topic == "/custom_odometry" && port.topic_type == "nav_msgs/msg/Odometry";
    });
  ASSERT_NE(source_port, layout->ports.end());
  EXPECT_EQ(std::count_if(layout->bindings.begin(), layout->bindings.end(), [&](const auto & binding) {
      return binding.from_port == source_port->id && binding.scope_component.empty();
    }), 2);
  EXPECT_TRUE(std::any_of(layout->bindings.begin(), layout->bindings.end(), [&](const auto & binding) {
      return binding.to_port == advertised_projection->id &&
             binding.from_port == estimator_component->id + "/estimate";
    }));


  auto reset = peer->create_client<rpp_ros_interfaces::srv::ResetEstimate>("/estimator_script/reset");
  ASSERT_TRUE(spin_until([&] {return reset->service_is_ready();}, [] {}));
  auto request = std::make_shared<rpp_ros_interfaces::srv::ResetEstimate::Request>();
  request->stamp = peer->now(); request->activate = true;
  request->state.assign(15, 0.0); request->state[0] = 9.0; request->state[1] = 4.0;
  request->covariance.assign(225, 0.0);
  for (std::size_t axis = 0; axis < 15; ++axis) {request->covariance[axis * 15 + axis] = 0.1;}
  auto response = reset->async_send_request(request);
  ASSERT_TRUE(spin_until([&] {return response.wait_for(0s) == std::future_status::ready;}, [] {}));
  EXPECT_EQ(response.get()->status, c::CODE_OK);
  ASSERT_TRUE(spin_until([&] {return odometry && odometry->pose.pose.position.x == 9.0 &&
      projection && projection->values[0] == 9.0;}, [] {}));
  EXPECT_DOUBLE_EQ(odometry->pose.pose.position.y, 4.0);

  auto pose_publisher = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("set_pose", 10);
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id = "map";
  pose.pose.pose.position.x = 6.0;
  pose.pose.pose.orientation.w = 1.0;
  for (std::size_t axis = 0; axis < 6; ++axis) {pose.pose.covariance[axis * 6 + axis] = 0.1;}
  ASSERT_TRUE(spin_until([&] {return odometry && odometry->pose.pose.position.x == 6.0;}, [&] {
    pose.header.stamp = peer->now(); pose_publisher->publish(pose);
  }));
  executor.remove_node(estimator); executor.remove_node(peer);
}

TEST_F(EstimatorNodeTest, NavigationWaitsForClockAndInitializesFromEarliestTimestamp)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"rpp_workspace", std::string(RPP_LOCALIZATION_SOURCE_DIR)},
      {"script_name", std::string("navigation_estimation")},
      {"configuration", std::string("ekf")},
      {"expose_navigation_topics", true}, {"use_sim_time", true},
      {"predict_to_current_time", false},
      {"frequency", 100.0}, {"publish_frequency", 100.0}});
  auto estimator = std::make_shared<rpp_localization::EstimatorScriptNode>(options);
  auto peer = std::make_shared<rclcpp::Node>("navigation_clock_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(estimator); executor.add_node(peer);
  const auto set_time = [&](std::int64_t time) {
    std::lock_guard<std::mutex> lock(estimator->get_clock()->get_clock_mutex());
    EXPECT_EQ(rcl_set_ros_time_override(estimator->get_clock()->get_clock_handle(), time), RCL_RET_OK);
  };
  ASSERT_TRUE(estimator->get_clock()->ros_time_is_active());
  set_time(1'000'000'000);

  std::optional<nav_msgs::msg::Odometry> odometry;
  auto subscription = peer->create_subscription<nav_msgs::msg::Odometry>("odometry/filtered", 10,
    [&](nav_msgs::msg::Odometry::ConstSharedPtr value) {odometry = *value;});
  auto publisher = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("pose/input", 10);
  const auto spin_until = [&](const std::function<bool()>& ready, const std::function<void()>& send) {
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!ready() && std::chrono::steady_clock::now() < end) {
      send(); executor.spin_some(); std::this_thread::sleep_for(10ms);
    }
    return ready();
  };
  ASSERT_TRUE(spin_until([&] {
    return publisher->get_subscription_count() > 0 && subscription->get_publisher_count() > 0;
  }, [] {}));

  geometry_msgs::msg::PoseWithCovarianceStamped earlier;
  earlier.header.frame_id = "map"; earlier.header.stamp.sec = 1; earlier.header.stamp.nanosec = 10'000'000;
  earlier.pose.pose.position.x = 2.0; earlier.pose.pose.orientation.w = 1.0;
  for (std::size_t axis = 0; axis < 6; ++axis) {earlier.pose.covariance[axis * 6 + axis] = 0.1;}
  auto later = earlier;
  later.header.stamp.nanosec = 20'000'000; later.pose.pose.position.x = 9.0;
  for (std::size_t axis = 0; axis < 6; ++axis) {later.pose.covariance[axis * 6 + axis] = 1e12;}
  // Both messages arrive ahead of /clock, with the later timestamp arriving first.
  publisher->publish(later); publisher->publish(earlier);
  for (std::size_t iteration = 0; iteration < 10; ++iteration) {
    executor.spin_some(); std::this_thread::sleep_for(10ms);
  }
  EXPECT_FALSE(odometry.has_value());

  std::int64_t current_time = 1'020'000'000;
  ASSERT_TRUE(spin_until([&] {
    return odometry && odometry->header.stamp.sec == 1 && odometry->header.stamp.nanosec == 20'000'000u;
  }, [&] {
    current_time += 10'000'000; set_time(current_time);
  }));
  // The precise earlier pose must initialize the filter; the later pose has negligible weight.
  EXPECT_NEAR(odometry->pose.pose.position.x, 2.0, 1e-6);
  EXPECT_EQ(odometry->header.stamp.sec, 1);
  EXPECT_EQ(odometry->header.stamp.nanosec, 20'000'000u);
  executor.remove_node(estimator); executor.remove_node(peer);
}
TEST_F(EstimatorNodeTest, GenericFutureMeasurementsWaitInTimestampOrderAndOwnTheirValues)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"rpp_workspace", std::string(RPP_LOCALIZATION_SOURCE_DIR)},
      {"script_name", std::string("localization_generic")}, {"configuration", std::string("ekf")},
      {"use_sim_time", true}, {"predict_to_current_time", false}, {"queue_capacity", 2},
      {"frequency", 100.0}, {"publish_frequency", 100.0}});
  auto estimator = std::make_shared<rpp_localization::EstimatorScriptNode>(options);
  auto peer = std::make_shared<rclcpp::Node>("generic_future_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(estimator); executor.add_node(peer);
  const auto set_time = [&](std::int64_t time) {
    std::lock_guard<std::mutex> lock(estimator->get_clock()->get_clock_mutex());
    EXPECT_EQ(rcl_set_ros_time_override(estimator->get_clock()->get_clock_handle(), time), RCL_RET_OK);
  };
  ASSERT_TRUE(estimator->get_clock()->ros_time_is_active());
  set_time(1'000'000'000);
  using Estimate = rpp_ros_interfaces::msg::EstimatorEstimate;
  std::optional<Estimate> estimate;
  auto subscription = peer->create_subscription<Estimate>("/estimator_script/estimate", 10,
    [&](Estimate::ConstSharedPtr message) {estimate = *message;});
  std::vector<double> values(15, 0.0), covariance(225, 0.0);
  for (std::size_t axis = 0; axis < 15; ++axis) {covariance[axis * 15 + axis] = 1e12;}
  values[0] = 9.0;
  ASSERT_EQ(estimator->submit_measurement(0, values, covariance, 1'020'000'000), c::CODE_OK);
  for (std::size_t axis = 0; axis < 15; ++axis) {covariance[axis * 15 + axis] = 0.1;}
  values[0] = 2.0;
  ASSERT_EQ(estimator->submit_measurement(0, values, covariance, 1'010'000'000), c::CODE_OK);
  values[0] = 1000.0;  // Accepted samples must not borrow these mutable vectors.
  ASSERT_EQ(estimator->submit_measurement(0, values, covariance, 1'030'000'000), c::CODE_BUDGET_EXCEEDED);
  for (std::size_t iteration = 0; iteration < 10; ++iteration) {
    executor.spin_some(); std::this_thread::sleep_for(10ms);
  }
  EXPECT_FALSE(estimate.has_value());
  std::int64_t current_time = 1'020'000'000;
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while ((!estimate || estimate->stamp.nanosec != 20'000'000u) && std::chrono::steady_clock::now() < deadline) {
    current_time += 10'000'000;
    set_time(current_time);
    executor.spin_some(); std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(estimate.has_value());
  EXPECT_EQ(estimate->stamp.sec, 1);
  EXPECT_EQ(estimate->stamp.nanosec, 20'000'000u);
  EXPECT_NEAR(estimate->state[0], 2.0, 1e-6);
  executor.remove_node(estimator); executor.remove_node(peer);
}

TEST_F(EstimatorNodeTest, ConfiguredSourceWorksWithoutNavigationAndSelectsItsDeclaredCoordinates)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"rpp_workspace", pose_x_workspace()},
      {"script_name", std::string("navigation_estimation")}, {"configuration", std::string("ekf")},
      {"expose_navigation_topics", false}, {"predict_to_current_time", false},
      {"measurement_sources.pose.topic", std::string("selected_pose")},
      {"measurement_sources.odometry.topic", std::string("")},
      {"measurement_sources.twist.topic", std::string("")},
      {"measurement_sources.imu.topic", std::string("")},
      {"publish_frequency", 100.0}});
  auto estimator = std::make_shared<rpp_localization::EstimatorScriptNode>(options);
  auto peer = std::make_shared<rclcpp::Node>("source_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(estimator); executor.add_node(peer);
  std::optional<rpp_ros_interfaces::msg::EstimatorEstimate> estimate;
  auto subscription = peer->create_subscription<rpp_ros_interfaces::msg::EstimatorEstimate>(
    "/estimator_script/estimate", 10,
    [&](rpp_ros_interfaces::msg::EstimatorEstimate::ConstSharedPtr message) {estimate = *message;});
  auto publisher = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("selected_pose", 10);
  geometry_msgs::msg::PoseWithCovarianceStamped measurement;
  measurement.header.frame_id = "map";
  measurement.pose.pose.position.x = 3.5;
  measurement.pose.pose.position.y = 9.0;
  measurement.pose.pose.orientation.w = 1.0;
  measurement.pose.covariance[0] = 0.04;
  bool sent = false;
  const auto end = std::chrono::steady_clock::now() + 10s;
  while ((!estimate || estimate->state.empty()) && std::chrono::steady_clock::now() < end) {
    if (!sent && publisher->get_subscription_count() && subscription->get_publisher_count()) {
      measurement.header.stamp = peer->now();
      publisher->publish(measurement);
      sent = true;
    }
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(estimate);
  ASSERT_EQ(estimate->state.size(), 15u);
  EXPECT_NEAR(estimate->state[0], 3.5, 1e-8);
  EXPECT_NEAR(estimate->state[1], 0.0, 1e-8);
  EXPECT_NEAR(estimate->covariance[0], 0.04, 1e-8);
  EXPECT_EQ(estimator->count_publishers("odometry/filtered"), 0u);
  executor.remove_node(estimator); executor.remove_node(peer);
}
TEST_F(EstimatorNodeTest, InputSourceIsNotUsedAsAMeasurement)
{
  // The navigation EKF has no input, so the listed pose source is dropped.
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"rpp_workspace", pose_x_workspace()},
      {"script_name", std::string("navigation_estimation")}, {"configuration", std::string("ekf")},
      {"expose_navigation_topics", false}, {"predict_to_current_time", false},
      {"input_sources", std::vector<std::string>{"Pose"}},
      {"measurement_sources.pose.topic", std::string("input_pose")},
      {"measurement_sources.odometry.topic", std::string("")},
      {"measurement_sources.twist.topic", std::string("")},
      {"measurement_sources.imu.topic", std::string("")},
      {"publish_frequency", 100.0}});
  auto estimator = std::make_shared<rpp_localization::EstimatorScriptNode>(options);
  auto peer = std::make_shared<rclcpp::Node>("input_source_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(estimator); executor.add_node(peer);
  std::optional<rpp_ros_interfaces::msg::EstimatorEstimate> estimate;
  auto subscription = peer->create_subscription<rpp_ros_interfaces::msg::EstimatorEstimate>(
    "/estimator_script/estimate", 10,
    [&](rpp_ros_interfaces::msg::EstimatorEstimate::ConstSharedPtr message) {estimate = *message;});
  auto publisher = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("input_pose", 10);
  geometry_msgs::msg::PoseWithCovarianceStamped measurement;
  measurement.header.frame_id = "map";
  measurement.pose.pose.position.x = 3.5;
  measurement.pose.pose.orientation.w = 1.0;
  measurement.pose.covariance[0] = 0.04;
  std::size_t sent = 0;
  const auto end = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < end) {
    if (publisher->get_subscription_count() && subscription->get_publisher_count()) {
      measurement.header.stamp = peer->now();
      publisher->publish(measurement);
      ++sent;
    }
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_GT(sent, 0u);
  EXPECT_TRUE(!estimate || estimate->state.empty());
  executor.remove_node(estimator); executor.remove_node(peer);
}
}  // namespace
