#include <cmath>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"

#include "test_framework.hpp"

SRF_TEST(ekf_frequency_is_live_and_topics_are_read_only) {
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  srf_engine::Context context;
  srf_localization::EkfNode ekf(context, "ekf", {{"odom0", std::string("odom")}});
  srf_engine::Node client(context, "ekf_client");
  rcl::SetParametersRequest request;
  rcl::Parameter p;
  p.name = "frequency";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  p.value.double_value = 4.0;
  request.parameters.push_back(p);
  p = {};
  p.name = "odom0";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  p.value.string_value = "other";
  request.parameters.push_back(p);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("ekf/set_parameters", request);
  CHECK_EQ(2U, response.results.size());
  if (response.results.size() == 2) {
    CHECK(response.results[0].successful);
    CHECK(!response.results[1].successful);
    CHECK(response.results[1].reason.find("read-only") != std::string::npos);
  }
  bool found = false;
  for (const auto& timer : context.timers().stats())
    if (std::abs(timer.period - 0.25) < 1e-9) found = true;  // 1 / 4 Hz
  CHECK(found);
}
