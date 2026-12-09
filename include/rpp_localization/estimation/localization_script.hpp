#pragma once

#include <rpp_cpp/context.hpp>
#include <rpp_cpp/plugin.hpp>
#include <rpp_plugin_types/rpp_interfaces/Estimator.hpp>
#include <rpp_interfaces/signal_router.hpp>
#include <rpp_localization/estimation/rpp_support.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace rpp_localization
{

// Shared-interface localization coordinator. ROS ingress can supply values in
// source field order; the router and covariance routes are prepared once.
// The application serializes calls and pauses execution before prepare().
class LocalizationEstimatorBinding
{
  using Router = rpp_interfaces::SignalRouter;
public:
  using Estimate = std::tuple<rpp::ListConst<double>, rpp::ListConst<double>, std::uint64_t, std::uint8_t>;
  // Keep the unnamed lookup for existing exclusive slots and select the first registered
  // estimator for list slots when the caller uses the legacy single-estimate interface.
  static std::optional<std::string> estimator_name(
    const rpp::ComponentContext & context, std::optional<std::string> requested = {})
  {
    if (requested) {
      return requested;
    }
    try {
      context.get_subcomponent_context("estimator");
      return std::nullopt;
    } catch (const rpp::LifecycleError &) {
      const auto estimators = context.enumerate_subcomponent_contexts("estimator");
      if (estimators.begin() != estimators.end()) {
        return (*estimators.begin())->get_name();
      }
      throw;
    }
  }

  explicit LocalizationEstimatorBinding(
    const rpp::ComponentContext& context, std::optional<std::string> estimator = {})
  : selected_name_(estimator_name(context, std::move(estimator)).value_or("")), context_(context)
  {empty_.resize(0);}

  void prepare(std::optional<rpp_interfaces::FieldLayout> input_source = {},
    const std::vector<rpp_interfaces::FieldLayout>& measurement_sources = {})
  {
    const auto& child = estimator_context();
    if (child.is_active()) {throw std::logic_error("Deactivate the estimator before preparing routes");}
    prepared_ = false;
    auto estimator = child.get_instance<rpp_interfaces::Estimator>();
    const auto description = estimator->getDesc().as_struct();
    instance_id_ = child.get_instance_id();
    state_layout_ = rpp_interfaces::FieldLayout(description.state.fields);
    if (!measurement_sources.empty() && measurement_sources.size() != description.measurements.size()) {
      throw std::invalid_argument("Provide one source layout per estimator measurement port");
    }
    router_ = Router{};
    measurements_.clear();
    state_signal_ = router_.add_signal("estimate");
    router_.add_source(state_signal_, "estimator", state_layout_);
    state_writer_ = router_.connect_output(state_signal_, state_layout_);
    state_reader_ = router_.connect_input(state_signal_, state_layout_);
    const rpp_interfaces::FieldLayout required_input(description.inputs.fields);
    input_layout_ = required_input;
    measurement_layouts_.clear();
    const auto available_input = input_source ? *input_source : required_input;
    input_signal_ = router_.add_signal("input");
    router_.add_source(input_signal_, "input", available_input);
    input_writer_ = router_.connect_output(input_signal_, available_input);
    input_reader_ = router_.connect_input(input_signal_, required_input);
    measurements_.reserve(description.measurements.size());
    for (std::size_t index = 0; index < description.measurements.size(); ++index) {
      const rpp_interfaces::FieldLayout required(description.measurements[index].fields);
      measurement_layouts_.push_back(required);
      const auto& available = measurement_sources.empty() ? required : measurement_sources[index];
      const auto signal = router_.add_signal("measurement" + std::to_string(index));
      router_.add_source(signal, "measurement", available);
      MeasurementRoute route;
      route.writer = router_.connect_output(signal, available);
      route.reader = router_.connect_input(signal, required);
      route.source_width = available.tangent_size();
      route.covariance_indices.reserve(required.tangent_size());
      for (const auto& field : required.fields()) {
        const auto source = rpp_interfaces::find_field(available, field.name);
        const auto range = available.ranges().at(source.value());
        for (std::size_t axis = 0; axis < range.tangent_size; ++axis) {
          route.covariance_indices.push_back(range.tangent_offset + axis);
        }
      }
      route.covariance.resize(matrix_size(required.tangent_size()));
      measurements_.push_back(std::move(route));
    }
    covariance_.resize(matrix_size(state_layout_.tangent_size()));
    router_.prepare_buffers();
    prepared_ = true;
  }

  std::uint8_t initialize(rpp::ListConst<double> state, rpp::ListConst<double> covariance,
    std::uint64_t time, bool activate = true)
  {
    namespace c = rpp_interfaces::contract;
    if (!prepared_) {prepare();}
    const auto& child = estimator_context();
    if (child.is_active()) {return c::CODE_REJECTED;}
    if (child.get_instance_id() != instance_id_) {return c::CODE_NOT_READY;}
    const auto status = child.get_instance<rpp_interfaces::Estimator>()->initialize(state, covariance, time);
    if ((status != c::CODE_OK && status != c::CODE_LIMITED) || !activate) {return status;}
    return child.activate().success ? status : c::CODE_NOT_READY;
  }

  std::uint8_t reset(rpp::ListConst<double> state, rpp::ListConst<double> covariance,
    std::uint64_t time, bool activate = true)
  {
    namespace c = rpp_interfaces::contract;
    if (!prepared_) {return c::CODE_NOT_READY;}
    const auto& child = estimator_context();
    if (child.get_instance_id() != instance_id_) {return c::CODE_NOT_READY;}
    const bool was_active = child.is_active();
    if (was_active && !child.deactivate().success) {return c::CODE_NOT_READY;}
    const auto status = child.get_instance<rpp_interfaces::Estimator>()->reset(state, covariance, time);
    if (status != c::CODE_OK && status != c::CODE_LIMITED) {
      if (was_active) {child.activate();}
      return status;
    }
    if (!activate) {return status;}
    return child.activate().success ? status : c::CODE_NOT_READY;
  }

  bool is_active() const
  {
    const auto result = context_.with_active_component<rpp_interfaces::Estimator>(
      estimator_slot_, selected_name_, [](auto&) {}, instance_id_);
    return prepared_ && result.first;
  }

  bool activate() const
  {
    const auto& child = estimator_context();
    return prepared_ && child.get_instance_id() == instance_id_ && child.activate().success;
  }
  bool deactivate() const
  {
    const auto& child = estimator_context();
    return prepared_ && child.get_instance_id() == instance_id_ &&
           (!child.is_active() || child.deactivate().success);
  }

  std::uint8_t predict(rpp::ListConst<double> source_input, rpp::ListConst<double> process_covariance,
    std::uint64_t time, std::uint64_t dt, std::uint64_t input_dt)
  {
    namespace c = rpp_interfaces::contract;
    if (!prepared_) {return c::CODE_NOT_READY;}
    const auto result = context_.with_active_component<rpp_interfaces::Estimator>(estimator_slot_, selected_name_,
      [&](auto& estimator) {
        if (!router_.write(input_writer_, source_input)) {return c::CODE_INVALID_INPUT;}
        return estimator.predict(router_.read(input_reader_), process_covariance, time, dt, input_dt);
      }, instance_id_);
    return result.second.value_or(c::CODE_NOT_READY);
  }

  std::uint8_t correct(std::uint32_t index, rpp::ListConst<double> source_measurement,
    rpp::ListConst<double> source_covariance, std::uint64_t time)
  {
    namespace c = rpp_interfaces::contract;
    if (!prepared_) {return c::CODE_NOT_READY;}
    if (index >= measurements_.size()) {return c::CODE_INVALID_INPUT;}
    const auto result = context_.with_active_component<rpp_interfaces::Estimator>(estimator_slot_, selected_name_,
      [&](auto& estimator) {
        auto& route = measurements_[index];
        if (source_covariance.size() != route.source_width * route.source_width ||
          !router_.write(route.writer, source_measurement)) {return c::CODE_INVALID_INPUT;}
        const auto& indices = route.covariance_indices;
        for (std::size_t row = 0; row < indices.size(); ++row) {
          for (std::size_t column = 0; column < indices.size(); ++column) {
            route.covariance[row * indices.size() + column] =
              source_covariance[indices[row] * route.source_width + indices[column]];
          }
        }
        return estimator.correct(index, router_.read(route.reader), route.covariance, time);
      }, instance_id_);
    return result.second.value_or(c::CODE_NOT_READY);
  }

  // Routing buffers are borrowed until the next estimate()/prepare() call.
  // Retained public snapshots are available from the Estimator plugin itself.
  Estimate estimate()
  {
    namespace c = rpp_interfaces::contract;
    if (!prepared_) {return failure(c::CODE_NOT_READY);}
    const auto result = context_.with_active_component<rpp_interfaces::Estimator>(estimator_slot_, selected_name_,
      [&](auto& estimator) -> Estimate {
        auto [state, covariance, time, status] = estimator.estimate();
        if (status != c::CODE_OK && status != c::CODE_LIMITED) {return failure(status);}
        if (covariance.size() != covariance_.size() || !router_.write(state_writer_, state)) {
          return failure(c::CODE_INCOMPATIBLE);
        }
        for (std::size_t index = 0; index < covariance.size(); ++index) {covariance_[index] = covariance[index];}
        return {router_.read(state_reader_), covariance_, time, status};
      }, instance_id_);
    if (!result.second) {return failure(c::CODE_NOT_READY);}
    return *result.second;
  }

  const rpp_interfaces::FieldLayout& state_layout() const {return state_layout_;}
  const rpp_interfaces::FieldLayout& input_layout() const {return input_layout_;}
  const std::vector<rpp_interfaces::FieldLayout>& measurement_layouts() const {return measurement_layouts_;}

private:
  const rpp::SubcomponentContext & estimator_context() const
  {
    return selected_name_.empty() ? context_.get_subcomponent_context(estimator_slot_) :
           context_.get_subcomponent_context(estimator_slot_, selected_name_);
  }

  struct MeasurementRoute
  {
    Router::RouteId writer{0}, reader{0};
    std::size_t source_width{0};
    std::vector<std::size_t> covariance_indices;
    rpp::List<double> covariance;
  };
  static std::size_t matrix_size(std::size_t width)
  {
    if (width != 0 && width > Router::max_values / width) {
      throw std::invalid_argument("Covariance exceeds prepared routing capacity");
    }
    return width * width;
  }
  Estimate failure(std::uint8_t status) const {return {empty_, empty_, 0, status};}

  const std::string estimator_slot_{"estimator"}, selected_name_;
  const rpp::ComponentContext& context_;
  std::string instance_id_;
  Router router_;
  Router::SignalId state_signal_{0}, input_signal_{0};
  Router::RouteId state_writer_{0}, state_reader_{0}, input_writer_{0}, input_reader_{0};
  rpp_interfaces::FieldLayout state_layout_, input_layout_;
  std::vector<rpp_interfaces::FieldLayout> measurement_layouts_;
  std::vector<MeasurementRoute> measurements_;
  rpp::List<double> covariance_, empty_;
  bool prepared_{false};
};

// Each estimator owns a disjoint state block. The published estimate uses one
// state row and a block-diagonal covariance in the same component order.
namespace c = rpp_interfaces::contract;

class GenericLocalizationScript
{
  using FieldLayout = rpp_interfaces::FieldLayout;
public:
  using Estimate = LocalizationEstimatorBinding::Estimate;
  RPP_COMPONENTS(
    {"estimator", "List[rpp_interfaces::Estimator]"},
    {"signal_source", "List[rpp_interfaces::SignalSource]"})

  explicit GenericLocalizationScript(
    const rpp::ComponentContext & context, std::optional<std::string> estimator = {})
  : context_(context), selected_(std::move(estimator))
  {}

  static auto estimator_name(
    const rpp::ComponentContext & context, std::optional<std::string> requested = {})
  {
    return LocalizationEstimatorBinding::estimator_name(context, std::move(requested));
  }

  static std::vector<std::string> estimator_names(
    const rpp::ComponentContext & context, const std::optional<std::string> & selected = {})
  {
    const auto configured = [](const rpp::SubcomponentContext & child) {
        const auto state = child.get_state();
        return state == rpp::LifecycleState::INACTIVE || state == rpp::LifecycleState::ACTIVE;
      };
    if (selected) {
      const auto & child = context.get_subcomponent_context("estimator", selected);
      return configured(child) ? std::vector<std::string>{*selected} : std::vector<std::string>{};
    }
    // Older exclusive configurations still use their selected estimator.
    try {
      const auto & child = context.get_subcomponent_context("estimator");
      return configured(child) ? std::vector<std::string>{child.get_name()} :
             std::vector<std::string>{};
    } catch (const rpp::LifecycleError &) {
      std::vector<std::string> names;
      for (const auto & child : context.enumerate_subcomponent_contexts("estimator")) {
        if (configured(*child)) {names.push_back(child->get_name());}
      }
      return names;
    }
  }

  void prepare(std::optional<FieldLayout> input_source = {},
    const std::vector<FieldLayout> & measurement_sources = {})
  {
    prepared_ = false;
    blocks_.clear();
    measurements_.clear();
    measurement_layouts_.clear();
    state_layout_ = {};
    input_layout_ = {};
    std::unordered_map<std::string, std::string> state_writers;
    std::vector<std::size_t> measurement_counts;
    for (const auto & name : estimator_names(context_, selected_)) {
      const auto & child = context_.get_subcomponent_context("estimator", name);
      const auto estimator = child.get_instance<rpp_interfaces::Estimator>();
      const auto description = estimator->getDesc().as_struct();
      const FieldLayout state(description.state.fields);
      const auto combined_width = state_layout_.tangent_size() + state.tangent_size();
      if (combined_width != 0 &&
        combined_width > rpp_interfaces::SignalRouter::max_values / combined_width)
      {
        throw std::invalid_argument("Combined covariance exceeds prepared routing capacity");
      }
      rpp_interfaces::validate_signal_source("localization state", name, state, state_writers);
      for (const auto & field : state.fields()) {
        state_writers.emplace(field.name, name);
      }
      blocks_.emplace_back(context_, name, state_layout_.size(), state_layout_.tangent_size(),
        state.size(), state.tangent_size());
      state_layout_ = rpp_interfaces::merge_fields(state_layout_, state);
      input_layout_ = rpp_interfaces::merge_fields(input_layout_, FieldLayout(description.inputs.fields));
      measurement_counts.push_back(description.measurements.size());
      for (std::size_t port = 0; port < description.measurements.size(); ++port) {
        measurements_.emplace_back(blocks_.size() - 1, static_cast<std::uint32_t>(port));
        measurement_layouts_.emplace_back(description.measurements[port].fields);
      }
    }
    if (blocks_.empty()) {
      throw std::invalid_argument("Configure at least one estimator");
    }
    if (!measurement_sources.empty() && measurement_sources.size() != measurement_layouts_.size()) {
      throw std::invalid_argument("Provide one source layout per estimator measurement port");
    }
    std::size_t first_measurement = 0;
    for (std::size_t index = 0; index < blocks_.size(); ++index) {
      const auto count = measurement_counts[index];
      std::vector<FieldLayout> sources;
      if (!measurement_sources.empty()) {
        sources.assign(measurement_sources.begin() + first_measurement,
          measurement_sources.begin() + first_measurement + count);
      }
      blocks_[index].binding.prepare(input_source ? *input_source : input_layout_, sources);
      first_measurement += count;
    }
    const auto tangent_width = state_layout_.tangent_size();
    state_.resize(state_layout_.size());
    covariance_.resize(tangent_width * tangent_width);
    for (std::size_t index = 0; index < covariance_.size(); ++index) {
      covariance_[index] = 0.0;
    }
    consistent_ = true;
    prepared_ = true;
  }

  std::uint8_t initialize(rpp::ListConst<double> state, rpp::ListConst<double> covariance,
    std::uint64_t time, bool activate = true)
  {
    if (!prepared_) {prepare();}
    return set_state(state, covariance, time, activate, false);
  }

  std::uint8_t reset(rpp::ListConst<double> state, rpp::ListConst<double> covariance,
    std::uint64_t time, bool activate = true)
  {
    if (!prepared_) {return c::CODE_NOT_READY;}
    return set_state(state, covariance, time, activate, true);
  }

  bool is_active() const
  {
    return prepared_ && consistent_ &&
           std::all_of(blocks_.begin(), blocks_.end(), [](const auto & block) {
             return block.binding.is_active();
           });
  }

  bool activate() const
  {
    if (!prepared_ || !consistent_) {return false;}
    for (auto block = blocks_.begin(); block != blocks_.end(); ++block) {
      if (!block->binding.activate()) {
        for (auto active = blocks_.begin(); active != block; ++active) {
          active->binding.deactivate();
        }
        return false;
      }
    }
    return true;
  }

  bool deactivate() const
  {
    bool success = prepared_;
    for (const auto & block : blocks_) {
      success = block.binding.deactivate() && success;
    }
    return success;
  }

  std::uint8_t predict(rpp::ListConst<double> input, rpp::ListConst<double> covariance,
    std::uint64_t time, std::uint64_t dt, std::uint64_t input_dt)
  {
    if (!prepared_ || !consistent_) {return c::CODE_NOT_READY;}
    if (blocks_.size() == 1) {
      return blocks_.front().binding.predict(input, covariance, time, dt, input_dt);
    }
    if (!valid_covariance(covariance)) {return c::CODE_INVALID_INPUT;}
    auto result = c::CODE_OK;
    for (std::size_t index = 0; index < blocks_.size(); ++index) {
      auto & block = blocks_[index];
      copy_covariance(block, covariance);
      const auto code = block.binding.predict(input, block.covariance, time, dt, input_dt);
      if (!success(code)) {
        // A partially advanced estimate must remain unavailable until reset.
        if (index != 0) {consistent_ = false;}
        return code;
      }
      if (code == c::CODE_LIMITED) {result = code;}
    }
    return result;
  }

  std::uint8_t correct(std::uint32_t index, rpp::ListConst<double> values,
    rpp::ListConst<double> covariance, std::uint64_t time)
  {
    if (!prepared_ || !consistent_) {return c::CODE_NOT_READY;}
    if (index >= measurements_.size()) {return c::CODE_INVALID_INPUT;}
    const auto [block, port] = measurements_[index];
    return blocks_[block].binding.correct(port, values, covariance, time);
  }

  Estimate estimate()
  {
    if (!prepared_ || !consistent_) {return failure(c::CODE_NOT_READY);}
    if (blocks_.size() == 1) {return blocks_.front().binding.estimate();}
    std::uint64_t time = 0;
    auto result = c::CODE_OK;
    const auto width = state_layout_.tangent_size();
    for (std::size_t index = 0; index < blocks_.size(); ++index) {
      auto & block = blocks_[index];
      auto [state, covariance, stamp, code] = block.binding.estimate();
      if (!success(code)) {return failure(code);}
      if (index == 0) {time = stamp;}
      if (stamp != time) {return failure(c::CODE_NOT_READY);}
      if (code == c::CODE_LIMITED) {result = code;}
      for (std::size_t axis = 0; axis < state.size(); ++axis) {
        state_[block.state_offset + axis] = state[axis];
      }
      for (std::size_t row = 0; row < block.tangent_width; ++row) {
        for (std::size_t column = 0; column < block.tangent_width; ++column) {
          covariance_[(row + block.tangent_offset) * width + column + block.tangent_offset] =
            covariance[row * block.tangent_width + column];
        }
      }
    }
    return {state_, covariance_, time, result};
  }

  const FieldLayout & state_layout() const {return state_layout_;}
  const FieldLayout & input_layout() const {return input_layout_;}
  const std::vector<FieldLayout> & measurement_layouts() const {return measurement_layouts_;}

  void assemble_initial_state(rpp::List<double> & state) const
  {
    state.resize(state_layout_.size());
    for (const auto & block : blocks_) {
      const auto & child = context_.get_subcomponent_context("estimator", block.name);
      const auto initial = child.find_parameter<std::vector<double>>("initial_state");
      const auto & layout = block.binding.state_layout();
      if (initial && !initial->empty()) {
        if (initial->size() != layout.size() || !layout.valid_row(*initial)) {
          throw std::invalid_argument(
                  "Estimator '" + block.name + "' initial_state must match its state layout");
        }
        for (std::size_t index = 0; index < initial->size(); ++index) {
          state[block.state_offset + index] = (*initial)[index];
        }
      } else {
        for (std::size_t index = 0; index < layout.size(); ++index) {
          state[block.state_offset + index] = 0.0;
        }
        for (std::size_t field = 0; field < layout.fields().size(); ++field) {
          if (layout.fields()[field].kind == c::COORDINATE_QUATERNION) {
            state[block.state_offset + layout.ranges()[field].offset + 3] = 1.0;
          }
        }
      }
    }
  }

  void assemble_estimator_covariance(
    const std::string & parameter, double default_diagonal, rpp::List<double> & covariance) const
  {
    const auto width = state_layout_.tangent_size();
    const std::vector<double> defaults;
    covariance.resize(width * width);
    for (std::size_t index = 0; index < covariance.size(); ++index) {covariance[index] = 0.0;}
    for (const auto & block : blocks_) {
      const auto & child = context_.get_subcomponent_context("estimator", block.name);
      try {
        const auto values = child.find_parameter<std::vector<double>>(parameter);
        const auto matrix = estimation::shared::parse_covariance_parameter(
          values ? *values : defaults, block.tangent_width, default_diagonal);
        for (std::size_t row = 0; row < block.tangent_width; ++row) {
          for (std::size_t column = 0; column < block.tangent_width; ++column) {
            covariance[(block.tangent_offset + row) * width + block.tangent_offset + column] =
              matrix(row, column);
          }
        }
      } catch (const std::exception & error) {
        throw std::invalid_argument(
                "Estimator '" + block.name + "' parameter '" + parameter + "': " + error.what());
      }
    }
  }

  std::pair<const std::string &, std::uint32_t> measurement_port(std::size_t index) const
  {
    const auto [block, port] = measurements_.at(index);
    return {blocks_[block].name, port};
  }

private:
  struct Block
  {
    Block(const rpp::ComponentContext & context, const std::string & name, std::size_t offset,
      std::size_t tangent, std::size_t size, std::size_t width)
    : binding(context, name), name(name), state_offset(offset), tangent_offset(tangent),
      tangent_width(width),
      state(size), covariance(width * width)
    {}

    LocalizationEstimatorBinding binding;
    std::string name;
    std::size_t state_offset, tangent_offset, tangent_width;
    rpp::List<double> state, covariance;
  };

  static bool success(std::uint8_t status)
  {return status == c::CODE_OK || status == c::CODE_LIMITED;}

  Estimate failure(std::uint8_t status) const {return {empty_, empty_, 0, status};}

  bool valid_covariance(rpp::ListConst<double> covariance) const
  {
    const auto width = state_layout_.tangent_size();
    if (covariance.size() != width * width) {return false;}
    for (const auto & row : blocks_) {
      for (const auto & column : blocks_) {
        if (row.tangent_offset == column.tangent_offset) {continue;}
        for (std::size_t y = 0; y < row.tangent_width; ++y) {
          for (std::size_t x = 0; x < column.tangent_width; ++x) {
            if (covariance[(y + row.tangent_offset) * width + x + column.tangent_offset] != 0.0) {
              return false;
            }
          }
        }
      }
    }
    return true;
  }

  void copy_covariance(Block & block, rpp::ListConst<double> covariance) const
  {
    const auto width = state_layout_.tangent_size();
    for (std::size_t row = 0; row < block.tangent_width; ++row) {
      for (std::size_t column = 0; column < block.tangent_width; ++column) {
        block.covariance[row * block.tangent_width + column] =
          covariance[(row + block.tangent_offset) * width + column + block.tangent_offset];
      }
    }
  }

  std::uint8_t set_state(rpp::ListConst<double> state, rpp::ListConst<double> covariance,
    std::uint64_t time, bool activate_after, bool reset_existing)
  {
    if (blocks_.size() == 1) {
      auto & binding = blocks_.front().binding;
      return reset_existing ? binding.reset(state, covariance, time, activate_after) :
             binding.initialize(state, covariance, time, activate_after);
    }
    if (state.size() != state_layout_.size() || !state_layout_.valid_row(state) ||
      !valid_covariance(covariance))
    {
      return c::CODE_INVALID_INPUT;
    }
    if (reset_existing && !deactivate()) {return c::CODE_NOT_READY;}
    auto result = c::CODE_OK;
    for (auto & block : blocks_) {
      for (std::size_t axis = 0; axis < block.state.size(); ++axis) {
        block.state[axis] = state[block.state_offset + axis];
      }
      copy_covariance(block, covariance);
      const auto code = reset_existing ?
        block.binding.reset(block.state, block.covariance, time, false) :
        block.binding.initialize(block.state, block.covariance, time, false);
      if (!success(code)) {
        consistent_ = false;
        return code;
      }
      if (code == c::CODE_LIMITED) {result = code;}
    }
    consistent_ = true;
    return !activate_after || activate() ? result : c::CODE_NOT_READY;
  }

  const rpp::ComponentContext & context_;
  const std::optional<std::string> selected_;
  std::vector<Block> blocks_;
  std::vector<std::pair<std::size_t, std::uint32_t>> measurements_;
  FieldLayout state_layout_, input_layout_;
  std::vector<FieldLayout> measurement_layouts_;
  rpp::List<double> state_, covariance_, empty_;
  bool prepared_{false}, consistent_{true};
};
}  // namespace rpp_localization
