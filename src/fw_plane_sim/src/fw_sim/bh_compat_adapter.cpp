// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 XGroundControl Maintainers <apt@xgroundcontrol.com>

#include "xgc_fw_dynamics/bh_compat_adapter.hpp"

#include <mutex>

namespace {

// Legacy single-instance C ABI shim. Prefer per-instance xgc_fw::OpenFwDynamics
// in new multi-vehicle C++ callers (such as FwSimulator::Agent).
std::mutex &legacyMutex() {
  static std::mutex m;
  return m;
}

xgc_fw::OpenFwDynamics &legacyInstance() {
  static xgc_fw::OpenFwDynamics instance;
  return instance;
}

}  // namespace

extern "C" {

void InitState(State_Init baseState) {
  std::lock_guard<std::mutex> lock(legacyMutex());
  legacyInstance().reset(xgc_fw::fromLegacyInit(baseState));
}

State_Output OutLoopCtrl_1(double High_input, double Vel_input, double Roll_input) {
  std::lock_guard<std::mutex> lock(legacyMutex());
  return xgc_fw::toLegacyOutput(
      legacyInstance().stepAltitudeSpeedRoll(High_input, Vel_input, Roll_input));
}

State_Output OutLoopCtrl_2(double High_input, double Vel_input, double Yaw_input) {
  std::lock_guard<std::mutex> lock(legacyMutex());
  return xgc_fw::toLegacyOutput(
      legacyInstance().stepAltitudeSpeedYaw(High_input, Vel_input, Yaw_input));
}

State_Output OutLoopCtrl_3(double Pitch_input, double Vel_input, double Roll_input) {
  std::lock_guard<std::mutex> lock(legacyMutex());
  return xgc_fw::toLegacyOutput(
      legacyInstance().stepPitchSpeedRoll(Pitch_input, Vel_input, Roll_input));
}

}  // extern "C"
