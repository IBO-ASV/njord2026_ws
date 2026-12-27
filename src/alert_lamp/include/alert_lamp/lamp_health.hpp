#pragma once

#include <algorithm>
#include "njord_interfaces/msg/health_state.hpp"

namespace alert_lamp
{
inline bool lampHealthFault(const njord_interfaces::msg::HealthState & health)
{
  using Signal = njord_interfaces::msg::HealthSignal;
  const auto critical = [](uint8_t s) {
      return s == Signal::ERROR || s == Signal::STALE || s == Signal::UNKNOWN;
    };
  if (!critical(health.summary_state)) {return false;}
  const auto missing_data = [](const Signal & s) {
      return s.message == "no publishers" || s.message == "publisher exists but no message received" ||
             s.message == "last message is stale" || s.message == "last message timeout exceeded";
    };
  const auto & signals = health.signals;
  const bool missing_bms = std::any_of(signals.begin(), signals.end(), [&](const auto & s) {
      return s.name == "micon" && missing_data(s);
    });
  if (!missing_bms) {return true;}
  // On this vessel the aggregate driver heartbeat requires both GNSS and BMS cells.
  const bool gnss_fresh = std::any_of(signals.begin(), signals.end(), [](const auto & s) {
      return s.name == "gnss" && s.state == Signal::OK && s.age_sec >= 0 && s.age_sec <= 1.5;
    });
  bool other_observed = false;
  for (const auto & s : signals) {
    if (s.name == "micon" && missing_data(s)) {continue;}
    if (s.name == "driver_heartbeat" && gnss_fresh && missing_data(s) &&
      s.message != "no publishers") {continue;}
    if (critical(s.state)) {return true;}
    other_observed |= s.state == Signal::OK || s.state == Signal::DEGRADED;
  }
  return !other_observed;
}
}  // namespace alert_lamp
