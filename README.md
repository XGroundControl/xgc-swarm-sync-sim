# Swarm Sync Sim

ROS Noetic simulation packages for aerial and ground vehicles (`sss_sim_env`,
`px4_rotor_sim`, `fw_plane_sim`, `tello_sim`, and `ugv_sim`).

## Upstream Provenance & Licensing

Derived from [`shupx/swarm_sync_sim`](https://github.com/shupx/swarm_sync_sim/tree/4837b511c3d2bcaa36448e5e5af51335004bafd8)
(commit `4837b511c3d2bcaa36448e5e5af51335004bafd8`).

- Copyright (c) 2024, Peixuan Shu — BSD 3-Clause License (see `LICENSE`).
- Upstream provenance summary: see `NOTICE`.
- Component, PX4/ECL, MAVROS, MAVLink v2, and 3D mesh notices: see `THIRD_PARTY_NOTICES.md`.

## Debian Packaging

The Debian build targets Ubuntu Focal and Noble on `amd64` with zero closed-source
prebuilt binaries (`libBHDynamic.so` replaced by clean-room `xgc_fw::OpenFwDynamics`).
Original launch files and default visual models are preserved without external
robot-description dependencies.

## Tello visual detail

The default `original` reads the original Tello URDF directly. With the
optional `tello_description` package on the ROS package path, choose a level
for a single vehicle or the fleet.

```bash
roslaunch tello_sim tello_visualizer_single.launch visual_detail:=high
roslaunch tello_sim multi_tello_sim.launch visual_detail:=low
```

The choices are `original`, `high`, `medium` and `low`. The environment
variable `XGC_TELLO_VISUAL_DETAIL` supplies a default for launchers that
do not set the argument. An explicit argument takes precedence. Only the
mesh URIs change. A missing description or a mismatched rotor layout
rejects the requested level before the simulation launches.
