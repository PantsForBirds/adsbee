# px4-ekf2 (vendored subset)

Vendored subset of the EKF2 estimator from [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot), the attitude,
heading and navigation filter for the ADSBee Winglet (ESP32-S3): IMU prediction aided by GNSS velocity and
position, barometric height and the magnetometer, with the EKF-GSF yaw estimator for heading from GNSS motion.

- **Upstream tag:** `v1.18.0`, commit `935addf1d6bec6e955b155494a52e7eb4b750eb3`
- **License:** BSD-3-Clause (see `LICENSE`, copied from the PX4-Autopilot root)

## What is vendored

Every file under `src/` is an unmodified copy from the tag, at the same path as in the PX4 tree (85 files): the
files the EKF2 core compiles or includes with the options in `shim/ekf2_adsbee_config.h`, and no others.

- `src/modules/ekf2/EKF/` — the estimator core: `ekf.cpp` and the prediction, covariance, fusion and terrain
  sources, the GNSS, barometer, magnetometer and zero-velocity/zero-rate aid sources, the IMU down-sampler, the
  output predictor, the bias estimators and the EKF-GSF yaw estimator (`yaw_estimator/`), plus the committed
  SymForce output (`python/ekf_derivation/generated/*.h`, `yaw_estimator/derivation/generated/*.h`) those sources
  include.
- `src/lib/{matrix,mathlib,geo,lat_lon_alt,world_magnetic_model,ringbuffer,atmosphere}` — the headers and sources
  the core includes; `world_magnetic_model` holds the declination, inclination and field strength tables.

A build compiles the 25 `.cpp` files under `src/modules/ekf2/EKF/` plus `src/lib/geo/geo.cpp`,
`src/lib/lat_lon_alt/lat_lon_alt.cpp`, `src/lib/world_magnetic_model/geo_mag_declination.cpp` and
`src/lib/atmosphere/atmosphere.cpp`, with `-include shim/ekf2_adsbee_config.h` and the include paths `shim`, `src`,
`src/lib`, `src/lib/matrix`, `src/modules/ekf2/EKF`, `src/modules/ekf2/EKF/aid_sources` and
`src/modules/ekf2/EKF/python`. As for `opendroneid-core-c`, that build glue goes in the CMakeLists of the code
that uses the estimator, not in this folder.

## Configuration

PX4 selects the EKF2 features at build time with Kconfig (`CONFIG_EKF2_*`). `shim/ekf2_adsbee_config.h` holds
that choice, with the reason for each option:

- **On:** GNSS (with the EKF-GSF yaw estimator), barometer, magnetometer, wind, terrain.
- **Off:** airspeed, sideslip, drag, barometer compensation, dual-antenna GNSS yaw, gravity, external vision,
  optical flow, range finder, auxiliary velocity, auxiliary global position, ranging beacon.

The magnetometer and wind options must match the state vector of the committed SymForce output, which has both
(PX4 regenerates it when either is off). Terrain is on although there is no range finder or optical flow, which
PX4's Kconfig does not offer: the magnetometer's 3-axis fusion only starts after its in-flight field alignment, and
that alignment needs the terrain handling's height of the last ground contact. The terrain estimate itself is never
valid in this configuration. What is fused is chosen at run time through the estimator's parameters
(`parameters`, e.g. `ekf2_mag_type`, `ekf2_mag_check`, `ekf2_decl_type`) and its `FusionControl`.

## adsbee shim (`shim/`, not upstream)

PX4 code expects PX4's build system, Kconfig and uORB. These headers stand in for them; they contain no estimator
logic:

- `ekf2_adsbee_config.h` — the `CONFIG_EKF2_*` choices and `MODULE_NAME`, force-included into every source.
- `px4_platform_common/defines.h` — `PX4_ISFINITE` and the float math constants from PX4's
  `platforms/common/include/px4_platform_common/defines.h`, without the NuttX/POSIX parts.
- `px4_platform_common/log.h` — `PX4_DEBUG/INFO/WARN/ERR`. The core logs only through `PX4_DEBUG`, which PX4's own
  builds compile out; here it is `ESP_LOGD` (tag `ekf2`) under ESP-IDF, so it is compiled out unless the log level
  includes DEBUG, and `printf` on host builds with `-DADSBEE_EKF2_VERBOSE=1`. Printing to the console from inside
  the filter step can stall it, so these messages are for debugging.
- `uORB/topics/estimator_aid_source{1,2,3}d.h` — plain structs with the fields of PX4's
  `msg/EstimatorAidSource{1,2,3}d.msg`, without uORB.

## What is intentionally omitted

- The PX4 module glue (`EKF2.cpp`, `EKF2Selector.*`, parameter definitions, Kconfig) and PX4's `CMakeLists.txt`
  files: they need PX4's build system and uORB. The core is driven directly through its `Ekf` class.
- The aid sources and SymForce output for the options that are off.
- Unit tests, documentation and the SymForce derivation scripts.

## Updating

`git ls-files firmware/modules/px4-ekf2/src` is the list of vendored files. Check out the new tag, copy each listed
path from it over `src/` and `cmp` every file against the tag. Diff the shim structs against the tag's
`msg/EstimatorAidSource{1,2,3}d.msg` and the options against the tag's `src/modules/ekf2/Kconfig`. Compile the
sources listed above, with any new `.cpp` that the tag's CMakeLists files (`src/modules/ekf2/CMakeLists.txt`,
`src/modules/ekf2/EKF/CMakeLists.txt` and those of its subfolders) add for an option that is on; add from the tag
any file the core now includes that is missing, and remove any file nothing includes any more. When an option changes, the same compile shows which upstream files to add or remove. Do not edit files
under `src/`: keep adsbee changes in `shim/` or in the code that calls the core.
