// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 XGroundControl Maintainers <apt@xgroundcontrol.com>

#pragma once

#include <array>
#include <memory>

namespace xgc_fw {

struct FwInitState {
  double north_m = 0.0;
  double east_m = 0.0;
  double down_m = -100.0;
  double speed_mps = 25.0;
  double pitch_rad = 0.0;
  double yaw_rad = 0.0;
  double roll_rad = 0.0;
};

struct FwStateOutput {
  double north_m = 0.0;
  double east_m = 0.0;
  double down_m = -100.0;
  double pitch_rad = 0.0;
  double yaw_rad = 0.0;
  double roll_rad = 0.0;
  double speed_mps = 25.0;
  double flight_path_deg = 0.0;
  double track_deg = 0.0;
  double aoa_deg = 0.0;
  double sideslip_deg = 0.0;
};

struct FwAirframeParams {
  double mass_kg = 11.0;
  double wing_area_m2 = 0.55;
  double wing_span_m = 2.90;
  double chord_m = 0.19;
  double rho_kg_m3 = 1.225;
  double gravity_mps2 = 9.80665;
  double ixx_kgm2 = 0.82;
  double iyy_kgm2 = 1.14;
  double izz_kgm2 = 1.76;

  // Aerodynamic coefficients (small civilian UAV trainer)
  double cl0 = 0.42;
  double cl_alpha = 4.90;
  double cl_q = 3.20;
  double cl_de = 0.36;
  double cd0 = 0.058;
  double k_induced = 0.048;
  double cy_beta = -0.75;
  double cy_dr = 0.18;
  double cl_beta = -0.09;
  double cl_p = -0.52;
  double cl_r = 0.14;
  double cl_da = 0.24;
  double cm0 = -0.02;
  double cm_alpha = -0.68;
  double cm_q = -11.5;
  double cm_de = -0.95;
  double cn_beta = 0.22;
  double cn_r = -0.28;
  double cn_dr = -0.11;
  double max_thrust_n = 95.0;

  // Operating envelope clamps
  double min_speed_mps = 18.0;
  double max_speed_mps = 32.0;
  double max_roll_deg = 40.0;
  double min_pitch_deg = -45.0;
  double max_pitch_deg = 15.0;
  double prop_brake_drag_n_per_mps = 4.5;
  double min_alt_m = 1.0;
  double step_dt_s = 0.025;
};

class IFwDynamicsBackend {
 public:
  virtual ~IFwDynamicsBackend() = default;
  virtual void reset(const FwInitState &init) = 0;
  virtual FwStateOutput stepAltitudeSpeedRoll(double alt_m, double speed_mps, double roll_deg) = 0;
  virtual FwStateOutput stepAltitudeSpeedYaw(double alt_m, double speed_mps, double yaw_deg) = 0;
  virtual FwStateOutput stepPitchSpeedRoll(double pitch_deg, double speed_mps, double roll_deg) = 0;
  virtual FwStateOutput state() const = 0;
};

class OpenFwDynamics final : public IFwDynamicsBackend {
 public:
  explicit OpenFwDynamics(const FwAirframeParams &params = FwAirframeParams{});

  void reset(const FwInitState &init) override;
  FwStateOutput stepAltitudeSpeedRoll(double alt_m, double speed_mps, double roll_deg) override;
  FwStateOutput stepAltitudeSpeedYaw(double alt_m, double speed_mps, double yaw_deg) override;
  FwStateOutput stepPitchSpeedRoll(double pitch_deg, double speed_mps, double roll_deg) override;
  FwStateOutput state() const override;

  double dt() const { return params_.step_dt_s; }

 private:
  // 13-element 6-DoF rigid-body state:
  // [0..2]=NED pos (m), [3..5]=body vel u,v,w (m/s),
  // [6..9]=unit quaternion (w,x,y,z body->NED), [10..12]=body rates p,q,r (rad/s)
  using Vec13 = std::array<double, 13>;

  struct Controls {
    double throttle = 0.3;
    double elevator_rad = 0.0;
    double aileron_rad = 0.0;
    double rudder_rad = 0.0;
  };

  Vec13 derivative(const Vec13 &x, const Controls &u) const;
  void integrateSubstep(const Controls &u, double h);
  Controls computeAutopilot(bool use_alt_hold, double alt_or_pitch_cmd,
                            double speed_cmd_mps, double roll_cmd_deg);
  FwStateOutput buildOutput() const;

  FwAirframeParams params_;
  Vec13 x_{};
  double int_speed_ = 0.0;
  double int_alt_ = 0.0;
  double int_pitch_ = 0.0;
  double int_roll_ = 0.0;
  double int_energy_bal_ = 0.0;
  double throttle_filt_ = 0.25;
  double elev_filt_ = 0.0;
  double ail_filt_ = 0.0;
  double rud_filt_ = 0.0;
  FwStateOutput last_out_{};
};

std::unique_ptr<IFwDynamicsBackend> createOpenFwBackend();

}  // namespace xgc_fw

namespace FwSimulator {
using IFwDynamicsBackend = xgc_fw::IFwDynamicsBackend;
using OpenFwDynamics = xgc_fw::OpenFwDynamics;
}  // namespace FwSimulator
