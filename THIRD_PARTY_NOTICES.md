# Third-Party Notices (`ros-noetic-xgc-swarm-sync-sim` — All 5 Open-Source Packages)

This package builds all five open-source ROS Noetic simulation packages from
`swarm_sync_sim` (`sss_sim_env`, `px4_rotor_sim`, `tello_sim`, `ugv_sim`, and
`fw_plane_sim`) with zero closed-source prebuilt binaries (`libBHDynamic.so` has
been completely replaced by clean-room BSD-3-Clause `xgc_fw::OpenFwDynamics`).

## 1. `swarm_sync_sim` Framework & Clean-Room `xgc_fw_dynamics`
- **Scope**: `sss_sim_env`, `px4_rotor_sim`, `tello_sim`, `ugv_sim`, `fw_plane_sim`
  (`open_fw_dynamics.{hpp,cpp}`, `bh_compat_adapter.{hpp,cpp}`).
- **License**: BSD-3-Clause (see `LICENSE`).

## 2. PX4 Autopilot & ECL Modules (`px4_rotor_sim` & `fw_plane_sim/src/px4_lib`)
- **Scope**: PX4/ECL utility & flight-control headers/sources under
  `src/px4_rotor_sim/src/mavros_px4_quadrotor_sim/px4_modules/` and
  `src/fw_plane_sim/src/px4_lib/`.
- **License**: BSD-3-Clause (Copyright PX4 Development Team / ECL Development Team).

## 3. MAVROS-Derived Simulation Layer (`px4_rotor_sim`)
- **Scope**: `11` adapted files under `src/px4_rotor_sim/src/mavros_px4_quadrotor_sim/mavros_sim/`.
- **Upstream License**: Tri-licensed GPLv3 / LGPLv3 / BSD-3-Clause (`mavlink/mavros`);
  selected under BSD-3-Clause retaining upstream headers.

## 4. Vendored MAVLink v2.0 C Library (`px4_rotor_sim`)
- **Scope**: `490` generated headers/XMLs under `src/px4_rotor_sim/include/mavlink/v2.0/`.
- **Upstream Project**: `mavlink/c_library_v2` (MIT License).

## 5. 3D Robot Visual Meshes (`px4_rotor_sim`, `tello_sim`, `ugv_sim`, `fw_plane_sim`)
- **OSRF Gazebo Models (`CC-BY-3.0`)**: `6` Cessna control-surface meshes under
  `src/fw_plane_sim/model/meshes/` (`elevators.dae`, `left_aileron.dae`, `left_flap.dae`,
  `right_aileron.dae`, `right_flap.dae`, `rudder.dae`) match upstream `osrf/gazebo_models`
  (`cessna/meshes/*.dae`, Creative Commons Attribution 3.0 Unported).
- **PX4 SITL Gazebo Classic / RotorS (`Apache-2.0`)**: `body.dae`, `propeller_{ccw,cw}.dae`,
  `iris_prop_{ccw,cw}.dae`, and `iris.stl` across `fw_plane_sim/model/meshes/` and
  `px4_rotor_sim/model/meshes/`.
- **Tello & UGV Visual Meshes**: Retained strictly for RViz display (`ugv_sim` dead
  Gazebo plugin stanzas removed).

## Optional Tello visual selection

The loader in `src/tello_sim/model/visual.py` and its tests are separate
XGroundControl contributions. Copyright 2027 XGroundControl contributors. It is covered by
LicenseRef-XGC-NonCommercial-1.0, included in LICENSES. Upstream terms for
the simulator, launch files and original Tello assets remain unchanged.
The optional external visual assets are distributed separately under the
notices of `tello_description`.
