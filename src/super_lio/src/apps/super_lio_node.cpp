

#include <memory>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <tbb/global_control.h>

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper = std::make_shared<ROSWrapper>();

  rcl_interfaces::msg::ParameterDescriptor tbb_descriptor;
  tbb_descriptor.description = "Maximum TBB parallelism (0 uses automatic scheduling)";
  tbb_descriptor.read_only = true;
  const int tbb_threads = data_wrapper->declare_parameter<int>(
      "lio.runtime.tbb_threads", 0, tbb_descriptor);
  std::optional<tbb::global_control> tbb_limit;
  if (tbb_threads > 0) {
    tbb_limit.emplace(tbb::global_control::max_allowed_parallelism, tbb_threads);
  } else if (tbb_threads < 0) {
    RCLCPP_WARN(data_wrapper->get_logger(), "lio.runtime.tbb_threads must be nonnegative. Using automatic scheduling.");
  }

  auto lio = std::make_shared<SuperLIO>();
  lio->setROSWrapper(data_wrapper);
  lio->init();

  auto timer = data_wrapper->create_wall_timer(
    std::chrono::milliseconds(2),
    [lio]() { lio->process(); },
    data_wrapper->getSensorCallbackGroup()
  );

  rclcpp::spin(data_wrapper);

  lio->saveMap();
  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
