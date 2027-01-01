// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 XGroundControl Maintainers <apt@xgroundcontrol.com>

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  double posiNInit;
  double posiEInit;
  double posiDInit;
  double velInit;
  double pitchInit;
  double yawInit;
  double rollInit;
} State_Init;

typedef struct {
  double posiNState;
  double posiEState;
  double posiDState;
  double pitchState;
  double yawState;
  double rollState;
  double velState;
  double velalphaState;
  double velbeteState;
  double alphaState;
  double beteState;
} State_Output;

void InitState(State_Init baseState);
State_Output OutLoopCtrl_1(double High_input, double Vel_input, double Roll_input);
State_Output OutLoopCtrl_2(double High_input, double Vel_input, double Yaw_input);
State_Output OutLoopCtrl_3(double Pitch_input, double Vel_input, double Roll_input);

#ifdef __cplusplus
}

#include "xgc_fw_dynamics/open_fw_dynamics.hpp"

namespace xgc_fw {

inline FwInitState fromLegacyInit(const State_Init &s) {
  FwInitState out;
  out.north_m = s.posiNInit;
  out.east_m = s.posiEInit;
  out.down_m = s.posiDInit;
  out.speed_mps = s.velInit;
  out.pitch_rad = s.pitchInit;
  out.yaw_rad = s.yawInit;
  out.roll_rad = s.rollInit;
  return out;
}

inline State_Output toLegacyOutput(const FwStateOutput &s) {
  State_Output out{};
  out.posiNState = s.north_m;
  out.posiEState = s.east_m;
  out.posiDState = s.down_m;
  out.pitchState = s.pitch_rad;
  out.yawState = s.yaw_rad;
  out.rollState = s.roll_rad;
  out.velState = s.speed_mps;
  out.velalphaState = s.flight_path_deg;
  out.velbeteState = s.track_deg;
  out.alphaState = s.aoa_deg;
  out.beteState = s.sideslip_deg;
  return out;
}

}  // namespace xgc_fw
#endif
