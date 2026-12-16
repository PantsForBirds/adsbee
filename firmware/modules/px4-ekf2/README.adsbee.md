# px4-ekf2 (vendored subset)

Vendored subset of the EKF2 estimator from [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot), intended for the
ADSBee Winglet AHRS (attitude and heading from the IMU, GNSS velocity/position and barometer on the ESP32-S3). Nothing
in the firmware builds it yet: a later change adds the adsbee wrapper and the build glue, which (as for
`opendroneid-core-c`) goes in the CMakeLists of the code that uses it, not in this folder.

- **Upstream tag:** `v1.18.0`, commit `935addf1d6bec6e955b155494a52e7eb4b750eb3`
- **License:** BSD-3-Clause (see `LICENSE`, copied from the PX4-Autopilot root)

## What is vendored

Every file under `src/` is an unmodified copy from the tag, at the same path as in the PX4 tree (83 files). Only the
files the EKF2 core includes or compiles in this configuration are taken. The magnetometer and wind states are
compiled in (the committed SymForce headers contain them) but are not meant to be used:

- `src/modules/ekf2/EKF/` — the estimator core: `ekf.cpp` and the prediction, covariance and fusion sources, the
  GNSS, barometer, magnetometer and zero-velocity/zero-rate aid sources, the IMU down-sampler, the output predictor,
  the bias estimator and the EKF-GSF yaw estimator (`yaw_estimator/`), plus the committed SymForce output
  (`python/ekf_derivation/generated/*.h`, `yaw_estimator/derivation/generated/*.h`) those sources include.
- `src/lib/{matrix,mathlib,geo,lat_lon_alt,world_magnetic_model,ringbuffer,atmosphere}` — the headers and sources
  the core includes.

The sources a build compiles are the 24 `.cpp` files under `src/modules/ekf2/EKF/` plus `src/lib/geo/geo.cpp`,
`src/lib/lat_lon_alt/lat_lon_alt.cpp`, `src/lib/world_magnetic_model/geo_mag_declination.cpp` and
`src/lib/atmosphere/atmosphere.cpp`, with `-include shim/ekf2_adsbee_config.h` and the include paths `shim`, `src`,
`src/lib`, `src/lib/matrix`, `src/modules/ekf2/EKF`, `src/modules/ekf2/EKF/aid_sources` and
`src/modules/ekf2/EKF/python`.

## adsbee shim (`shim/`, not upstream)

PX4 code expects PX4's build system, Kconfig and uORB. These headers stand in for them; they contain no estimator logic:

- `ekf2_adsbee_config.h` — the `CONFIG_EKF2_*` choices PX4 takes from Kconfig (on: GNSS, barometer, magnetometer,
  wind; everything else off) and `MODULE_NAME`. The magnetometer and wind states stay compiled because the committed
  SymForce headers contain them.
- `px4_platform_common/defines.h` — `PX4_ISFINITE` and the float math constants from PX4's
  `platforms/common/include/px4_platform_common/defines.h`, without the NuttX/POSIX parts.
- `px4_platform_common/log.h` — `PX4_DEBUG/INFO/WARN/ERR`, compiled out unless `ADSBEE_EKF2_VERBOSE=1`.
- `uORB/topics/estimator_aid_source{1,2,3}d.h` — plain structs with the fields of PX4's
  `msg/EstimatorAidSource{1,2,3}d.msg`, without uORB.

## What is intentionally omitted

- The PX4 module glue (`EKF2.cpp`, `EKF2Selector.*`, parameter definitions, Kconfig) and PX4's `CMakeLists.txt`
  files — they need PX4's build system and uORB; adsbee drives the core directly.
- Aid sources and SymForce output for airspeed, sideslip, drag, optical flow, range finder, terrain, external vision,
  auxiliary velocity/position, ranging beacon, gravity and dual-antenna GNSS yaw — not built in this configuration.
- Unit tests, documentation and the SymForce derivation scripts.

## Updating

`git ls-files firmware/modules/px4-ekf2/src` is the list of vendored files. Check out the new tag, copy each listed
path from it over `src/` (then `cmp` every file against the tag), and diff the shim structs against the tag's
`msg/EstimatorAidSource{1,2,3}d.msg`. Compile the sources listed above; if the core now includes a file that is
missing, add it from the tag. Do not edit files under `src/`: keep adsbee changes in `shim/` or in the code that
calls the core.
