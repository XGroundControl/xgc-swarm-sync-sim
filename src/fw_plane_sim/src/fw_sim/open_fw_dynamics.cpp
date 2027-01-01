// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 XGroundControl Maintainers <apt@xgroundcontrol.com>

#include "xgc_fw_dynamics/open_fw_dynamics.hpp"

#include <algorithm>
#include <cmath>

namespace xgc_fw {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr int kRk4Substeps = 5;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double sanitize(double v, double fallback) {
  return std::isfinite(v) ? v : fallback;
}

double wrapPi(double rad) {
  double r = std::fmod(rad + kPi, kTwoPi);
  if (r < 0.0) {
    r += kTwoPi;
  }
  return r - kPi;
}

double wrapTwoPi(double rad) {
  double r = std::fmod(rad, kTwoPi);
  if (r < 0.0) {
    r += kTwoPi;
  }
  return r;
}

struct EulerAngles {
  double roll;
  double pitch;
  double yaw;
};

std::array<double, 4> eulerToQuat(double roll, double pitch, double yaw) {
  const double cr = std::cos(0.5 * roll);
  const double sr = std::sin(0.5 * roll);
  const double cp = std::cos(0.5 * pitch);
  const double sp = std::sin(0.5 * pitch);
  const double cy = std::cos(0.5 * yaw);
  const double sy = std::sin(0.5 * yaw);
  return {
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
  };
}

EulerAngles quatToEuler(double w, double x, double y, double z) {
  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = clampVal(2.0 * (w * y - z * x), -1.0, 1.0);
  const double pitch = std::asin(sinp);

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);
  return {roll, pitch, yaw};
}

std::array<double, 3> rotateBodyToNed(double w, double x, double y, double z,
                                      double bx, double by, double bz) {
  const double r00 = 1.0 - 2.0 * (y * y + z * z);
  const double r01 = 2.0 * (x * y - w * z);
  const double r02 = 2.0 * (x * z + w * y);
  const double r10 = 2.0 * (x * y + w * z);
  const double r11 = 1.0 - 2.0 * (x * x + z * z);
  const double r12 = 2.0 * (y * z - w * x);
  const double r20 = 2.0 * (x * z - w * y);
  const double r21 = 2.0 * (y * z + w * x);
  const double r22 = 1.0 - 2.0 * (x * x + y * y);
  return {
      r00 * bx + r01 * by + r02 * bz,
      r10 * bx + r11 * by + r12 * bz,
      r20 * bx + r21 * by + r22 * bz,
  };
}

std::array<double, 3> gravityInBody(double w, double x, double y, double z,
                                    double g) {
  const double r20 = 2.0 * (x * z - w * y);
  const double r21 = 2.0 * (y * z + w * x);
  const double r22 = 1.0 - 2.0 * (x * x + y * y);
  return {r20 * g, r21 * g, r22 * g};
}

}  // namespace

OpenFwDynamics::OpenFwDynamics(const FwAirframeParams &params) : params_(params) {
  reset(FwInitState{});
}

void OpenFwDynamics::reset(const FwInitState &init) {
  const double n = sanitize(init.north_m, 0.0);
  const double e = sanitize(init.east_m, 0.0);
  const double d = sanitize(init.down_m, -100.0);
  const double v = clampVal(sanitize(init.speed_mps, 25.0), 10.0, 45.0);
  const double roll = clampVal(sanitize(init.roll_rad, 0.0), -1.2, 1.2);
  const double pitch = clampVal(sanitize(init.pitch_rad, 0.0), -1.0, 1.0);
  const double yaw = wrapPi(sanitize(init.yaw_rad, 0.0));

  const auto q = eulerToQuat(roll, pitch, yaw);
  x_ = {n, e, d, v, 0.0, 0.0, q[0], q[1], q[2], q[3], 0.0, 0.0, 0.0};

  int_speed_ = 0.0;
  int_alt_ = 0.0;
  int_pitch_ = 0.0;
  int_roll_ = 0.0;
  int_energy_bal_ = 0.0;

  const double qbar = 0.5 * params_.rho_kg_m3 * v * v;
  const double cl_trim =
      (params_.mass_kg * params_.gravity_mps2) / std::max(qbar * params_.wing_area_m2, 1.0);
  const double cd_trim = params_.cd0 + params_.k_induced * cl_trim * cl_trim;
  throttle_filt_ = clampVal((qbar * params_.wing_area_m2 * cd_trim) / params_.max_thrust_n, 0.05, 0.8);
  elev_filt_ = 0.0;
  ail_filt_ = 0.0;
  rud_filt_ = 0.0;

  last_out_ = buildOutput();
}

OpenFwDynamics::Vec13 OpenFwDynamics::derivative(const Vec13 &s,
                                                 const Controls &u) const {
  Vec13 dx{};
  const double ub = s[3];
  const double vb = s[4];
  const double wb = s[5];
  double qw = s[6], qx = s[7], qy = s[8], qz = s[9];
  const double qn = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  if (qn > 1e-12) {
    qw /= qn;
    qx /= qn;
    qy /= qn;
    qz /= qn;
  }
  const double p = s[10];
  const double q = s[11];
  const double r = s[12];

  const auto v_ned = rotateBodyToNed(qw, qx, qy, qz, ub, vb, wb);
  dx[0] = v_ned[0];
  dx[1] = v_ned[1];
  dx[2] = v_ned[2];

  const double airspeed = std::max(std::sqrt(ub * ub + vb * vb + wb * wb), 2.0);
  const double alpha = clampVal(std::atan2(wb, std::max(ub, 1.0)), -0.35, 0.35);
  const double beta = std::asin(clampVal(vb / airspeed, -0.5, 0.5));
  const double qbar = 0.5 * params_.rho_kg_m3 * airspeed * airspeed;
  const double qbar_s = qbar * params_.wing_area_m2;
  const double inv_2v = 1.0 / (2.0 * airspeed);

  const double cl = clampVal(
      params_.cl0 + params_.cl_alpha * alpha +
          params_.cl_q * (q * params_.chord_m * inv_2v) +
          params_.cl_de * u.elevator_rad,
      -1.2, 1.5);
  const double cd = params_.cd0 + params_.k_induced * cl * cl + 0.08 * beta * beta;
  const double cy = params_.cy_beta * beta + params_.cy_dr * u.rudder_rad;

  const double ca = std::cos(alpha);
  const double sa = std::sin(alpha);
  const double fx_aero = qbar_s * (-cd * ca + cl * sa);
  const double fy_aero = qbar_s * cy;
  const double fz_aero = qbar_s * (-cd * sa - cl * ca);

  const double thr = clampVal(u.throttle, 0.0, 1.0);
  const double prop_brake = (1.0 - thr) * params_.prop_brake_drag_n_per_mps * std::max(airspeed - 12.0, 0.0);
  const double thrust = thr * params_.max_thrust_n - prop_brake;
  const auto gb = gravityInBody(qw, qx, qy, qz, params_.gravity_mps2);

  dx[3] = (fx_aero + thrust) / params_.mass_kg + gb[0] + r * vb - q * wb;
  dx[4] = fy_aero / params_.mass_kg + gb[1] + p * wb - r * ub;
  dx[5] = fz_aero / params_.mass_kg + gb[2] + q * ub - p * vb;

  // Quaternion propagation
  dx[6] = 0.5 * (-qx * p - qy * q - qz * r);
  dx[7] = 0.5 * (qw * p + qy * r - qz * q);
  dx[8] = 0.5 * (qw * q - qx * r + qz * p);
  dx[9] = 0.5 * (qw * r + qx * q - qy * p);

  // Aerodynamic moments
  const double l_mom = qbar_s * params_.wing_span_m *
                       (params_.cl_beta * beta +
                        params_.cl_p * (p * params_.wing_span_m * inv_2v) +
                        params_.cl_r * (r * params_.wing_span_m * inv_2v) +
                        params_.cl_da * u.aileron_rad);
  const double m_mom = qbar_s * params_.chord_m *
                       (params_.cm0 + params_.cm_alpha * alpha +
                        params_.cm_q * (q * params_.chord_m * inv_2v) +
                        params_.cm_de * u.elevator_rad);
  const double n_mom = qbar_s * params_.wing_span_m *
                       (params_.cn_beta * beta +
                        params_.cn_r * (r * params_.wing_span_m * inv_2v) +
                        params_.cn_dr * u.rudder_rad);

  dx[10] = (l_mom + (params_.iyy_kgm2 - params_.izz_kgm2) * q * r) / params_.ixx_kgm2;
  dx[11] = (m_mom + (params_.izz_kgm2 - params_.ixx_kgm2) * r * p) / params_.iyy_kgm2;
  dx[12] = (n_mom + (params_.ixx_kgm2 - params_.iyy_kgm2) * p * q) / params_.izz_kgm2;
  return dx;
}

void OpenFwDynamics::integrateSubstep(const Controls &u, double h) {
  const Vec13 k1 = derivative(x_, u);
  Vec13 tmp{};
  for (std::size_t i = 0; i < 13; ++i) tmp[i] = x_[i] + 0.5 * h * k1[i];
  const Vec13 k2 = derivative(tmp, u);
  for (std::size_t i = 0; i < 13; ++i) tmp[i] = x_[i] + 0.5 * h * k2[i];
  const Vec13 k3 = derivative(tmp, u);
  for (std::size_t i = 0; i < 13; ++i) tmp[i] = x_[i] + h * k3[i];
  const Vec13 k4 = derivative(tmp, u);

  for (std::size_t i = 0; i < 13; ++i) {
    const double next = x_[i] + (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    if (std::isfinite(next)) {
      x_[i] = next;
    }
  }

  // Renormalize quaternion
  const double qn =
      std::sqrt(x_[6] * x_[6] + x_[7] * x_[7] + x_[8] * x_[8] + x_[9] * x_[9]);
  if (qn > 1e-12) {
    x_[6] /= qn;
    x_[7] /= qn;
    x_[8] /= qn;
    x_[9] /= qn;
  } else {
    x_[6] = 1.0;
    x_[7] = x_[8] = x_[9] = 0.0;
  }

  // Protect body rates and forward airspeed against numerical divergence
  x_[3] = clampVal(x_[3], 6.0, 60.0);
  x_[4] = clampVal(x_[4], -15.0, 15.0);
  x_[5] = clampVal(x_[5], -15.0, 15.0);
  x_[10] = clampVal(x_[10], -4.0, 4.0);
  x_[11] = clampVal(x_[11], -4.0, 4.0);
  x_[12] = clampVal(x_[12], -4.0, 4.0);
}

OpenFwDynamics::Controls OpenFwDynamics::computeAutopilot(
    bool use_alt_hold, double alt_or_pitch_cmd, double speed_cmd_mps,
    double roll_cmd_deg) {
  const double dt = params_.step_dt_s;
  const auto eul = quatToEuler(x_[6], x_[7], x_[8], x_[9]);
  const auto v_ned = rotateBodyToNed(x_[6], x_[7], x_[8], x_[9], x_[3], x_[4], x_[5]);
  const double speed = std::max(std::sqrt(v_ned[0] * v_ned[0] + v_ned[1] * v_ned[1] + v_ned[2] * v_ned[2]), 2.0);
  const double alt_m = -x_[2];
  const double hdot = -v_ned[2];
  const double gamma = std::asin(clampVal(hdot / speed, -0.95, 0.95));
  const double alpha = clampVal(std::atan2(x_[5], std::max(x_[3], 1.0)), -0.35, 0.35);
  const double beta = std::asin(clampVal(x_[4] / speed, -0.5, 0.5));

  const double v_sp = clampVal(sanitize(speed_cmd_mps, 25.0),
                               params_.min_speed_mps, params_.max_speed_mps);
  const double phi_sp = clampVal(sanitize(roll_cmd_deg, 0.0),
                                 -params_.max_roll_deg, params_.max_roll_deg) *
                        kDegToRad;

  double theta_sp = 0.0;
  double hdot_sp = 0.0;
  if (use_alt_hold) {
    const double alt_sp = clampVal(sanitize(alt_or_pitch_cmd, alt_m),
                                   params_.min_alt_m, 10000.0);
    const double alt_err = alt_sp - alt_m;
    // Asymmetric climb/sink rate envelope matching typical fixed-wing trainer performance
    hdot_sp = clampVal(0.36 * alt_err, -4.2, 7.5);
    const double gamma_sp = std::asin(clampVal(hdot_sp / std::max(speed, 12.0), -0.30, 0.32));

    // Trim AOA estimate for current airspeed and bank angle
    const double qbar = 0.5 * params_.rho_kg_m3 * speed * speed;
    const double load_factor = 1.0 / std::max(std::cos(eul.roll), 0.5);
    const double cl_req =
        (params_.mass_kg * params_.gravity_mps2 * load_factor) /
        std::max(qbar * params_.wing_area_m2, 1.0);
    const double alpha_trim = clampVal((cl_req - params_.cl0) / params_.cl_alpha, -0.10, 0.18);

    const double gamma_err = gamma_sp - gamma;
    if (std::abs(alt_err) < 25.0) {
      int_alt_ = clampVal(int_alt_ + alt_err * dt, -8.0, 8.0);
    } else {
      int_alt_ *= 0.98;
    }
    int_energy_bal_ = clampVal(int_energy_bal_ + gamma_err * dt, -0.15, 0.15);

    const double raw_theta =
        gamma_sp + alpha_trim + 0.55 * gamma_err + 0.35 * int_energy_bal_ + 0.008 * int_alt_;
    theta_sp = clampVal(raw_theta, -11.0 * kDegToRad, params_.max_pitch_deg * kDegToRad);
  } else {
    const double p_deg = clampVal(sanitize(alt_or_pitch_cmd, 0.0),
                                  params_.min_pitch_deg, params_.max_pitch_deg);
    theta_sp = p_deg * kDegToRad;
    hdot_sp = speed * std::sin(clampVal(theta_sp - alpha, -0.75, 0.35));
    int_alt_ = 0.0;
    int_energy_bal_ = 0.0;
  }

  // Total energy / airspeed throttle loop
  const double v_err = v_sp - speed;
  int_speed_ = clampVal(int_speed_ + v_err * dt, -10.0, 10.0);
  const double qbar = 0.5 * params_.rho_kg_m3 * speed * speed;
  const double load_factor = 1.0 / std::max(std::cos(eul.roll), 0.5);
  const double cl_est =
      (params_.mass_kg * params_.gravity_mps2 * load_factor) /
      std::max(qbar * params_.wing_area_m2, 1.0);
  const double cd_est = params_.cd0 + params_.k_induced * cl_est * cl_est;
  const double drag_ff = qbar * params_.wing_area_m2 * cd_est +
                         (1.0 - throttle_filt_) * params_.prop_brake_drag_n_per_mps * std::max(speed - 12.0, 0.0);
  const double climb_ff = params_.mass_kg * params_.gravity_mps2 * std::sin(gamma);
  const double tecs_edot = 0.5 * (hdot_sp - hdot) * (params_.gravity_mps2 / std::max(speed, 12.0));
  const double thrust_cmd =
      drag_ff + climb_ff + params_.mass_kg * (1.65 * v_err + 0.45 * int_speed_ + 0.35 * tecs_edot);
  const double throttle_cmd = clampVal(thrust_cmd / params_.max_thrust_n, 0.0, 1.0);

  // Roll inner loop (aileron)
  const double phi_err = phi_sp - eul.roll;
  int_roll_ = clampVal(int_roll_ + phi_err * dt, -0.30, 0.30);
  const double p_sp = clampVal(3.8 * phi_err + 0.8 * int_roll_, -2.2, 2.2);
  const double ail_cmd = clampVal(0.45 * (p_sp - x_[10]) + 0.12 * phi_err, -0.45, 0.45);

  // Pitch inner loop (elevator, negative deflection = nose up)
  const double theta_err = theta_sp - eul.pitch;
  int_pitch_ = clampVal(int_pitch_ + theta_err * dt, -0.35, 0.35);
  const double turn_q_ff =
      (params_.gravity_mps2 / std::max(speed, 12.0)) * std::sin(eul.roll) * std::tan(clampVal(eul.roll, -0.8, 0.8));
  const double q_sp = clampVal(4.2 * theta_err + 1.2 * int_pitch_ + turn_q_ff, -2.0, 2.0);
  const double elev_cmd =
      clampVal(-(0.65 * (q_sp - x_[11]) + 0.40 * theta_err + 0.45 * int_pitch_), -0.45, 0.45);

  // Coordinated turn yaw damper (rudder, negative deflection = yaw right)
  const double r_sp =
      (params_.gravity_mps2 / std::max(speed, 12.0)) * std::sin(eul.roll) * std::cos(eul.pitch);
  const double rud_cmd = clampVal(-0.55 * (r_sp - x_[12]) + 0.90 * beta, -0.40, 0.40);

  // Actuator smoothing
  const double a_surf = dt / (0.04 + dt);
  const double a_thr = dt / (0.12 + dt);
  throttle_filt_ += a_thr * (throttle_cmd - throttle_filt_);
  elev_filt_ += a_surf * (elev_cmd - elev_filt_);
  ail_filt_ += a_surf * (ail_cmd - ail_filt_);
  rud_filt_ += a_surf * (rud_cmd - rud_filt_);

  return {throttle_filt_, elev_filt_, ail_filt_, rud_filt_};
}

FwStateOutput OpenFwDynamics::buildOutput() const {
  const auto eul = quatToEuler(x_[6], x_[7], x_[8], x_[9]);
  const auto v_ned = rotateBodyToNed(x_[6], x_[7], x_[8], x_[9], x_[3], x_[4], x_[5]);
  const double speed = std::sqrt(v_ned[0] * v_ned[0] + v_ned[1] * v_ned[1] + v_ned[2] * v_ned[2]);
  const double safe_v = std::max(speed, 1e-6);

  FwStateOutput out;
  out.north_m = x_[0];
  out.east_m = x_[1];
  out.down_m = x_[2];
  out.pitch_rad = eul.pitch;
  out.yaw_rad = wrapTwoPi(eul.yaw);
  out.roll_rad = eul.roll;
  out.speed_mps = speed;
  out.flight_path_deg = std::asin(clampVal(-v_ned[2] / safe_v, -1.0, 1.0)) * kRadToDeg;
  out.track_deg = std::atan2(v_ned[1], v_ned[0]) * kRadToDeg;
  out.aoa_deg = std::atan2(x_[5], std::max(x_[3], 1.0)) * kRadToDeg;
  out.sideslip_deg = std::asin(clampVal(x_[4] / safe_v, -1.0, 1.0)) * kRadToDeg;
  return out;
}

FwStateOutput OpenFwDynamics::stepAltitudeSpeedRoll(double alt_m,
                                                    double speed_mps,
                                                    double roll_deg) {
  const Controls u = computeAutopilot(true, alt_m, speed_mps, roll_deg);
  const double sub_dt = params_.step_dt_s / static_cast<double>(kRk4Substeps);
  for (int i = 0; i < kRk4Substeps; ++i) {
    integrateSubstep(u, sub_dt);
  }
  last_out_ = buildOutput();
  return last_out_;
}

FwStateOutput OpenFwDynamics::stepAltitudeSpeedYaw(double alt_m,
                                                   double speed_mps,
                                                   double yaw_deg) {
  const auto v_ned = rotateBodyToNed(x_[6], x_[7], x_[8], x_[9], x_[3], x_[4], x_[5]);
  const double speed = std::max(std::sqrt(v_ned[0] * v_ned[0] + v_ned[1] * v_ned[1] + v_ned[2] * v_ned[2]), 10.0);
  const double track_rad = std::atan2(v_ned[1], v_ned[0]);
  const double yaw_cmd_rad = sanitize(yaw_deg, track_rad * kRadToDeg) * kDegToRad;
  const double yaw_err = wrapPi(yaw_cmd_rad - track_rad);

  const double yaw_rate_cmd = clampVal(0.95 * yaw_err, -0.55, 0.55);
  const double roll_cmd_deg =
      clampVal(std::atan((speed * yaw_rate_cmd) / params_.gravity_mps2) * kRadToDeg,
               -params_.max_roll_deg, params_.max_roll_deg);
  return stepAltitudeSpeedRoll(alt_m, speed_mps, roll_cmd_deg);
}

FwStateOutput OpenFwDynamics::stepPitchSpeedRoll(double pitch_deg,
                                                 double speed_mps,
                                                 double roll_deg) {
  const Controls u = computeAutopilot(false, pitch_deg, speed_mps, roll_deg);
  const double sub_dt = params_.step_dt_s / static_cast<double>(kRk4Substeps);
  for (int i = 0; i < kRk4Substeps; ++i) {
    integrateSubstep(u, sub_dt);
  }
  last_out_ = buildOutput();
  return last_out_;
}

FwStateOutput OpenFwDynamics::state() const {
  return last_out_;
}

std::unique_ptr<IFwDynamicsBackend> createOpenFwBackend() {
  return std::make_unique<OpenFwDynamics>();
}

}  // namespace xgc_fw
