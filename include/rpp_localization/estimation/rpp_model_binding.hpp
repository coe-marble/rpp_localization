#pragma once

#include "rpp_localization/estimation/rpp_support.hpp"

#include <rpp_cpp/context.hpp>
#include <rpp_plugin_types/rpp_interfaces/Model.hpp>
#include <rpp_schema/rpp_interfaces/ModelDesc.hpp>
#include <capnp_gen/rpp_interfaces/model/constants.capnp.h>

#include <algorithm>
#include <numeric>
#include <optional>
#include <unordered_map>

namespace rpp_localization::estimation::shared
{
// Prepared translation between the numerical core and the generated Model API.
// No live Model pointer is retained beyond an owner's active-component guard.
class ModelBinding final : public ProcessModel
{
public:
  class Call
  {
  public:
    Call(ModelBinding& binding, rpp_interfaces::Model& model) : binding_(binding)
    {binding_.backend_ = &model; binding_.last_code = codes::CODE_OK;}
    ~Call() {binding_.backend_ = nullptr;}
    Call(const Call&) = delete;
    Call& operator=(const Call&) = delete;
  private:
    ModelBinding& binding_;
  };

  explicit ModelBinding(const rpp_schema::rpp_interfaces::ModelDesc_Native& description,
    const NativeStateObservation* projection = nullptr)
  : state_layout(description.state.fields), input_layout(description.inputs.fields),
    prediction_layout(description.prediction.fields), observation_layout(description.observations.fields),
    features(description.features), space_(vector_space(state_layout)),
    prediction_route_(rpp_interfaces::field_route(state_layout, prediction_layout)),
    prediction_tangent_(tangent_route(state_layout, prediction_layout))
  {
    if (prediction_layout.size() == 0 || !(features & codes::MODEL_PREDICT)) {
      throw std::invalid_argument("Estimator model must predict a nonempty subset of its state");
    }
    state_packet_.resize(state_layout.size());
    input_packet_.resize(input_layout.size());
    if (projection) {
      observation_projection_ = projection->observation_state_indices();
      if (observation_projection_.size() != observation_layout.size()) {
        throw std::invalid_argument("Native state observation width does not match the model description");
      }
    }
  }

  const VectorSpace& state_space() const override {return space_;}
  Eigen::Index input_size() const override {return static_cast<Eigen::Index>(input_layout.size());}
  const std::vector<Eigen::Index>& observation_projection() const {return observation_projection_;}

  bool predict(VectorIn state, VectorIn input, TimeNs time, TimeNs dt,
    TimeNs input_dt, VectorOut next) const override
  {
    if (!pack(state, input)) {return false;}
    auto [values, status] = backend_->predict(state_packet_, input_packet_, time, dt, input_dt);
    if (!result(status, values, prediction_layout.size())) {return false;}
    next = state;
    for (std::size_t index = 0; index < prediction_route_.size(); ++index) {
      next(static_cast<Eigen::Index>(prediction_route_[index])) = values[index];
    }
    return true;
  }

  bool linearize(VectorIn state, VectorIn input, TimeNs time, TimeNs dt,
    TimeNs input_dt, MatrixOut a) const override
  {
    if (!pack(state, input)) {return false;}
    auto [values, b, status] = backend_->linearize(state_packet_, input_packet_, time, dt, input_dt);
    // A is [prediction tangent x state tangent].
    const auto columns = state_layout.tangent_size();
    if (!result(status, values, prediction_layout.tangent_size() * columns) ||
      !result(codes::CODE_OK, b, prediction_layout.tangent_size() * input_layout.size())) {return false;}
    a.setIdentity();
    for (std::size_t row = 0; row < prediction_tangent_.size(); ++row) {
      for (std::size_t column = 0; column < columns; ++column) {
        a(static_cast<Eigen::Index>(prediction_tangent_[row]), static_cast<Eigen::Index>(column)) =
          values[row * columns + column];
      }
    }
    return true;
  }

  bool observe(VectorIn state, VectorIn input, TimeNs time, TimeNs input_dt,
    const std::vector<std::size_t>& route, VectorOut values) const
  {
    if (!pack(state, input)) {return false;}
    auto [full, status] = backend_->observe(state_packet_, input_packet_, time, input_dt);
    if (!result(status, full, observation_layout.size())) {return false;}
    for (std::size_t index = 0; index < route.size(); ++index) {
      values(static_cast<Eigen::Index>(index)) = full[route[index]];
    }
    return true;
  }

  // Rows select observation tangent coordinates.
  bool observation_jacobian(VectorIn state, VectorIn input, TimeNs time, TimeNs input_dt,
    const std::vector<std::size_t>& rows, MatrixOut h) const
  {
    if (!pack(state, input)) {return false;}
    auto [full, b, status] = backend_->observationJacobian(state_packet_, input_packet_, time, input_dt);
    const auto columns = state_layout.tangent_size();
    if (!result(status, full, observation_layout.tangent_size() * columns) ||
      !result(codes::CODE_OK, b, observation_layout.tangent_size() * input_layout.size())) {return false;}
    for (std::size_t row = 0; row < rows.size(); ++row) {
      for (std::size_t column = 0; column < columns; ++column) {
        h(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
          full[rows[row] * columns + column];
      }
    }
    return true;
  }

  rpp_interfaces::FieldLayout state_layout, input_layout, prediction_layout, observation_layout;
  std::uint8_t features;
  mutable std::uint8_t last_code{codes::CODE_OK};

private:
  bool pack(VectorIn state, VectorIn input) const
  {
    if (!backend_) {last_code = codes::CODE_NOT_READY; return false;}
    write_vector(state, state_packet_);
    write_vector(input, input_packet_);
    return true;
  }
  bool result(std::uint8_t code, rpp::ListConst<double> values, std::size_t expected) const
  {
    if (code != codes::CODE_OK && code != codes::CODE_LIMITED) {last_code = code; return false;}
    if (values.size() != expected) {last_code = codes::CODE_INCOMPATIBLE; return false;}
    for (std::size_t index = 0; index < expected; ++index) {
      if (!std::isfinite(values[index])) {last_code = codes::CODE_INFEASIBLE; return false;}
    }
    if (code == codes::CODE_LIMITED) {last_code = code;}
    return true;
  }

  VectorSpace space_;
  std::vector<std::size_t> prediction_route_, prediction_tangent_;
  std::vector<Eigen::Index> observation_projection_;
  mutable rpp::List<double> state_packet_, input_packet_;
  rpp_interfaces::Model* backend_{nullptr};
};

class CompositeModelBinding final : public ProcessModel
{
public:
  CompositeModelBinding(const rpp::ComponentContext & context, std::uint8_t process_features)
  : context_(context)
  {
    std::unordered_map<std::string, std::string> predictions, observations;
    const rpp::SubcomponentContext * selected = nullptr;
    try {selected = &context.get_subcomponent_context(slot_);} catch (const rpp::LifecycleError &) {}
    for (const auto & child : context.enumerate_subcomponent_contexts(slot_)) {
      if (selected && child.get() != selected) {continue;}
      const auto & name = child->get_name();
      if (!child->is_native()) {
        throw std::invalid_argument("Prepared estimation requires native model '" + name + "'");
      }
      const auto plugin = child->get_instance<rpp_interfaces::Model>();
      auto binding = std::make_unique<ModelBinding>(plugin->getDesc().as_struct(),
        dynamic_cast<const NativeStateObservation *>(plugin.get()));
      if ((binding->features & process_features) != process_features) {
        throw std::invalid_argument("Model '" + name + "' lacks required prediction operations");
      }
      const auto declare_source = [&](const std::string & signal,
          const rpp_interfaces::FieldLayout & fields, auto & sources) {
          rpp_interfaces::validate_signal_source(signal, name, fields, sources);
          for (const auto & field : fields.fields()) {sources.emplace(field.name, name);}
        };
      declare_source("model prediction", binding->prediction_layout, predictions);
      declare_source("model observation", binding->observation_layout, observations);
      state_layout = rpp_interfaces::merge_fields(state_layout, binding->state_layout);
      input_layout = rpp_interfaces::merge_fields(input_layout, binding->input_layout);
      observation_layout = rpp_interfaces::merge_fields(observation_layout, binding->observation_layout);
      stages_.emplace_back(name, child->get_instance_id(), std::move(binding));
    }
    if (stages_.empty()) {throw std::invalid_argument("Configure at least one estimator model");}
    if (state_layout.size() > 1024) {throw std::invalid_argument("Estimator state width exceeds 1024");}
    space_.emplace(vector_space(state_layout));
    observation_projection_.resize(observation_layout.size());
    bool direct_observations = true;
    for (auto & stage : stages_) {
      stage.state = rpp_interfaces::field_route(state_layout, stage.binding->state_layout);
      stage.input = rpp_interfaces::field_route(input_layout, stage.binding->input_layout);
      stage.prediction = rpp_interfaces::field_route(state_layout, stage.binding->prediction_layout);
      stage.local_prediction = rpp_interfaces::field_route(
        stage.binding->state_layout, stage.binding->prediction_layout);
      stage.observation = rpp_interfaces::field_route(observation_layout, stage.binding->observation_layout);
      stage.observation_rows.resize(stage.observation.size());
      std::iota(stage.observation_rows.begin(), stage.observation_rows.end(), std::size_t{0});
      stage.state_tangent = tangent_route(state_layout, stage.binding->state_layout);
      stage.prediction_tangent = tangent_route(state_layout, stage.binding->prediction_layout);
      stage.local_prediction_tangent = tangent_route(
        stage.binding->state_layout, stage.binding->prediction_layout);
      stage.observation_tangent = tangent_route(observation_layout, stage.binding->observation_layout);
      stage.observation_tangent_rows.resize(stage.observation_tangent.size());
      std::iota(stage.observation_tangent_rows.begin(), stage.observation_tangent_rows.end(), std::size_t{0});
      stage.local_state.resize(stage.state.size());
      stage.local_input.resize(stage.input.size());
      stage.next.resize(stage.state.size());
      stage.observed.resize(stage.observation.size());
      stage.a.resize(stage.state_tangent.size(), stage.state_tangent.size());
      stage.h.resize(stage.observation_tangent.size(), stage.state_tangent.size());
      const auto & projection = stage.binding->observation_projection();
      if (projection.size() != stage.observation.size()) {
        direct_observations = false;
        continue;
      }
      for (std::size_t row = 0; row < projection.size(); ++row) {
        observation_projection_[stage.observation[row]] = stage.state.at(projection[row]);
      }
    }
    if (!direct_observations) {observation_projection_.clear();}
  }

  const VectorSpace & state_space() const override {return *space_;}
  Eigen::Index input_size() const override {return static_cast<Eigen::Index>(input_layout.size());}
  const std::vector<Eigen::Index> & observation_projection() const {return observation_projection_;}

  std::vector<rpp_interfaces::FieldLayout> observation_layouts() const
  {
    std::vector<rpp_interfaces::FieldLayout> layouts;
    for (const auto & stage : stages_) {
      if (stage.binding->observation_layout.size() != 0) {
        layouts.push_back(stage.binding->observation_layout);
      }
    }
    return layouts;
  }

  bool supports_observation(const rpp_interfaces::FieldLayout & layout, std::uint8_t features) const
  {
    const auto route = rpp_interfaces::field_route(observation_layout, layout);
    for (const auto & stage : stages_) {
      if (observes(stage, route) && (stage.binding->features & features) != features) {
        return false;
      }
    }
    return true;
  }

  bool predict(VectorIn state, VectorIn input, TimeNs time, TimeNs dt,
    TimeNs input_dt, VectorOut next) const override
  {
    if (stages_.size() == 1) {
      const auto & stage = stages_.front();
      return invoke(stage, [&] {return stage.binding->predict(state, input, time, dt, input_dt, next);});
    }
    // Every stage reads the same pre-prediction state. Only its output fields are scattered.
    next = state;
    for (const auto & stage : stages_) {
      gather(stage, state, input);
      if (!invoke(stage, [&] {
          return stage.binding->predict(stage.local_state, stage.local_input, time, dt,
                   input_dt, stage.next);
        })) {return false;}
      for (std::size_t row = 0; row < stage.prediction.size(); ++row) {
        next[stage.prediction[row]] = stage.next[stage.local_prediction[row]];
      }
    }
    return true;
  }

  bool linearize(VectorIn state, VectorIn input, TimeNs time, TimeNs dt,
    TimeNs input_dt, MatrixOut a) const override
  {
    if (stages_.size() == 1) {
      const auto & stage = stages_.front();
      return invoke(stage, [&] {return stage.binding->linearize(state, input, time, dt, input_dt, a);});
    }
    a.setIdentity();
    for (const auto & stage : stages_) {
      gather(stage, state, input);
      if (!invoke(stage, [&] {
          return stage.binding->linearize(stage.local_state, stage.local_input, time, dt,
                   input_dt, stage.a);
        })) {return false;}
      for (std::size_t row = 0; row < stage.prediction_tangent.size(); ++row) {
        const auto destination = stage.prediction_tangent[row];
        a.row(destination).setZero();
        for (std::size_t column = 0; column < stage.state_tangent.size(); ++column) {
          a(destination, stage.state_tangent[column]) = stage.a(stage.local_prediction_tangent[row], column);
        }
      }
    }
    return true;
  }

  bool observe(VectorIn state, VectorIn input, TimeNs time, TimeNs input_dt,
    const std::vector<std::size_t> & route, VectorOut values) const
  {
    if (stages_.size() == 1) {
      const auto & stage = stages_.front();
      return invoke(stage, [&] {
        return stage.binding->observe(state, input, time, input_dt, route, values);
      });
    }
    return bind_observation(state, input, route, &Stage::observation, &Stage::observation_rows,
      [&](const Stage & stage, VectorIn local_state, VectorIn local_input, const auto & rows) {
        return stage.binding->observe(local_state, local_input, time, input_dt, rows, stage.observed);
      }, [&](const Stage & stage, std::size_t target, std::size_t row) {
        values[target] = stage.observed[row];
      });
  }

  // Route selects observation tangent rows.
  bool observation_jacobian(VectorIn state, VectorIn input, TimeNs time, TimeNs input_dt,
    const std::vector<std::size_t> & route, MatrixOut h) const
  {
    if (stages_.size() == 1) {
      const auto & stage = stages_.front();
      return invoke(stage, [&] {
        return stage.binding->observation_jacobian(state, input, time, input_dt, route, h);
      });
    }
    h.setZero();
    return bind_observation(state, input, route, &Stage::observation_tangent,
      &Stage::observation_tangent_rows,
      [&](const Stage & stage, VectorIn local_state, VectorIn local_input, const auto & rows) {
        return stage.binding->observation_jacobian(local_state, local_input, time, input_dt,
                 rows, stage.h);
      }, [&](const Stage & stage, std::size_t target, std::size_t row) {
        for (std::size_t column = 0; column < stage.state_tangent.size(); ++column) {
          h(target, stage.state_tangent[column]) = stage.h(row, column);
        }
      });
  }

  rpp_interfaces::FieldLayout state_layout, input_layout, observation_layout;
  mutable std::uint8_t last_code{codes::CODE_OK};

  template<class Operation>
  std::uint8_t with_active_models(const Operation & operation)
  {
    last_code = codes::CODE_OK;
    return with_active_models(0, operation);
  }

private:
  struct Stage
  {
    Stage(std::string name, std::string instance_id, std::unique_ptr<ModelBinding> binding)
    : name(std::move(name)), instance_id(std::move(instance_id)), binding(std::move(binding))
    {}

    std::string name, instance_id;
    std::unique_ptr<ModelBinding> binding;
    std::vector<std::size_t> state, input, prediction, local_prediction, observation, observation_rows;
    std::vector<std::size_t> state_tangent, prediction_tangent, local_prediction_tangent;
    std::vector<std::size_t> observation_tangent, observation_tangent_rows;
    mutable Vector local_state, local_input, next, observed;
    mutable Matrix a, h;
  };

  static void gather(const Stage & stage, VectorIn state, VectorIn input)
  {
    for (std::size_t index = 0; index < stage.state.size(); ++index) {
      stage.local_state[index] = state[stage.state[index]];
    }
    for (std::size_t index = 0; index < stage.input.size(); ++index) {
      stage.local_input[index] = input[stage.input[index]];
    }
  }

  static bool observes(const Stage & stage, const std::vector<std::size_t> & route)
  {
    return std::any_of(route.begin(), route.end(), [&](const auto row) {
             return std::find(stage.observation.begin(), stage.observation.end(), row) !=
                    stage.observation.end();
    });
  }

  template<class Operation>
  std::uint8_t with_active_models(std::size_t index, const Operation & operation)
  {
    if (index == stages_.size()) {return operation();}
    auto & stage = stages_[index];
    const auto call = context_.with_active_component<rpp_interfaces::Model>(
      slot_, stage.name, [&](auto & plugin) {
        const ModelBinding::Call guard(*stage.binding, plugin);
        return with_active_models(index + 1, operation);
      }, stage.instance_id);
    return call.second.value_or(codes::CODE_NOT_READY);
  }

  template<class Callback>
  bool invoke(const Stage & stage, const Callback & callback) const
  {
    const bool success = callback();
    if (stage.binding->last_code != codes::CODE_OK) {last_code = stage.binding->last_code;}
    return success;
  }

  using StageRoute = std::vector<std::size_t> Stage::*;

  // Route and stage_route use the same coordinates: stored values or tangent rows.
  template<class Evaluate, class Scatter>
  bool bind_observation(VectorIn state, VectorIn input, const std::vector<std::size_t> & route,
    StageRoute stage_route, StageRoute stage_rows, const Evaluate & evaluate, const Scatter & scatter) const
  {
    for (const auto & stage : stages_) {
      const auto & rows = stage.*stage_route;
      const auto used = std::any_of(route.begin(), route.end(), [&](auto value) {
          return std::find(rows.begin(), rows.end(), value) != rows.end();
        });
      if (!used) {continue;}
      gather(stage, state, input);
      if (!invoke(stage, [&] {
          return evaluate(stage, stage.local_state, stage.local_input, stage.*stage_rows);
        })) {return false;}
      for (std::size_t target = 0; target < route.size(); ++target) {
        const auto row = std::find(rows.begin(), rows.end(), route[target]);
        if (row != rows.end()) {
          scatter(stage, target, static_cast<std::size_t>(row - rows.begin()));
        }
      }
    }
    return true;
  }

  const rpp::ComponentContext & context_;
  const std::string slot_{"model"};
  std::vector<Stage> stages_;
  std::optional<VectorSpace> space_;
  std::vector<Eigen::Index> observation_projection_;
};

class ObservationBindingModel final : public ObservationModel
{
public:
  ObservationBindingModel(const CompositeModelBinding& model, rpp_interfaces::FieldLayout layout)
  : layout(std::move(layout)), model_(model), space_(vector_space(this->layout)),
    route_(rpp_interfaces::field_route(model.observation_layout, this->layout)),
    tangent_route_(tangent_route(model.observation_layout, this->layout)),
    covariance(this->layout.tangent_size(), this->layout.tangent_size()),
    measurement(this->layout.size()),
    validator(std::make_unique<CovarianceValidator>(static_cast<Eigen::Index>(this->layout.tangent_size())))
  {
    if (!model.observation_projection().empty()) {
      projection_.reserve(route_.size());
      for (const auto index : route_) {projection_.push_back(model.observation_projection()[index]);}
    }
  }

  Eigen::Index state_size() const override {return model_.state_space().size();}
  Eigen::Index input_size() const override {return model_.input_size();}
  const VectorSpace& observation_space() const override {return space_;}
  const std::vector<Eigen::Index>* state_projection() const noexcept override
  {return projection_.empty() ? nullptr : &projection_;}
  bool observe(VectorIn state, VectorIn input, TimeNs time, TimeNs input_dt,
    VectorOut values) const override
  {return model_.observe(state, input, time, input_dt, route_, values);}
  bool jacobian(VectorIn state, VectorIn input, TimeNs time, TimeNs input_dt,
    MatrixOut h) const override
  {return model_.observation_jacobian(state, input, time, input_dt, tangent_route_, h);}

  rpp_interfaces::FieldLayout layout;
private:
  const CompositeModelBinding& model_;
  VectorSpace space_;
  std::vector<std::size_t> route_, tangent_route_;
  std::vector<Eigen::Index> projection_;
public:
  Matrix covariance;
  Vector measurement;
  std::unique_ptr<CovarianceValidator> validator;
};
}  // namespace rpp_localization::estimation::shared
