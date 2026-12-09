#include <rpp_localization/ros/estimator_node_entry.hpp>

int main(int argc, char ** argv)
{
  rpp_localization::EstimatorNodeDefaults defaults;
  defaults.configuration = "ukf";
  defaults.slot_manager_logger_name = "ukf_SM";
  defaults.script_name = "navigation_estimation";
  defaults.expose_navigation = true;
  return rpp_localization::run_estimator_node(argc, argv, defaults);
}
