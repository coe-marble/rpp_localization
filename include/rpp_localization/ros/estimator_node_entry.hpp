#pragma once

#include <string>

namespace rpp_localization
{
struct EstimatorNodeDefaults
{
  std::string configuration;
  std::string script_name{"localization_generic"};
  bool expose_navigation{false};
  std::string slot_manager_logger_name{"estimator_SM"};
};

int run_estimator_node(int argc, char ** argv, EstimatorNodeDefaults defaults = {});
}  // namespace rpp_localization
