# Third-Party Notices

See `NOTICE` for the upstream project, `LICENSE` for its BSD terms, and
`THIRD_PARTY_LICENSES.txt` for the notices and terms of the third-party
components below. The binary package includes these notices and terms in
`/usr/share/doc/ros-noetic-xgc-swarm-sync-sim/copyright`. Terms apply to
the respective files and contributions.

## 1. Swarm Sync Sim and fixed-wing dynamics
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
- **Scope**: 471 C headers and 18 XML message definitions under `src/px4_rotor_sim/include/mavlink/v2.0/`.
- **Upstream Project**: [MAVLink](https://mavlink.io/en/#license) (MIT).
  The Heimdal-derived parts of `mavlink_sha256.h` retain their BSD-3-Clause
  notices, including the Royal Institute of Technology attribution.

## 5. 3D Robot Visual Meshes (`px4_rotor_sim`, `tello_sim`, `ugv_sim`, `fw_plane_sim`)
- **Cessna C-172**. Model by Carlos Agüero from the
  [OSRF Gazebo collection](https://github.com/osrf/gazebo_models/tree/master/cessna).
  The elevator, aileron, flap and rudder DAE meshes in `fw_plane_sim/model/meshes/`
  are unchanged. Their STL counterparts are converted versions. See
  [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/) and the
  [collection notice](https://github.com/osrf/gazebo_models/blob/master/LICENSE).
- **Plane and 3DR Iris**. The `body.dae`, `propeller_{ccw,cw}.dae`,
  `iris_prop_{ccw,cw}.dae` and `iris.stl` originals come from
  [PX4 SITL Gazebo Classic](https://github.com/PX4/PX4-SITL_gazebo-classic/tree/main/models).
  The accompanying STL conversions are used in the simulator. The PX4 package
  declares BSD. For [RotorS description](https://github.com/ethz-asl/rotors_simulator/tree/master/rotors_description)
  contributions, see Apache-2.0. Both sets of notices accompany the models.
- **Tello & UGV Visual Meshes**: Retained strictly for RViz display (`ugv_sim` dead
  Gazebo plugin stanzas removed).

## Optional Tello visual selection

The loader in `src/tello_sim/model/visual.py` and its tests are separate
XGroundControl contributions. Copyright 2027 XGroundControl contributors. They are covered by
LicenseRef-XGC-NonCommercial-1.0, included in LICENSES. Upstream terms for
the simulator, launch files and original Tello assets remain unchanged.
The optional external visual assets are distributed separately under the
notices of `tello_description`.
