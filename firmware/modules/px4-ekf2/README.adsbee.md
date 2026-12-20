# px4-ekf2 (vendored subset)

Vendored subset of the EKF2 estimator from [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot), the attitude,
heading and navigation filter for the ADSBee Winglet (ESP32-S3): IMU prediction aided by GNSS velocity and
position, barometric height and the magnetometer, with the EKF-GSF yaw estimator for heading from GNSS motion.

- **Upstream tag:** `v1.18.0`, commit `935addf1d6bec6e955b155494a52e7eb4b750eb3`
- **License:** BSD-3-Clause (see `LICENSE`, copied from the PX4-Autopilot root)

## What is vendored

`src/` holds these upstream directories, whole and unmodified, at the same paths as in the PX4 tree:

```
src/modules/ekf2/EKF
src/lib/matrix
src/lib/mathlib
src/lib/geo
src/lib/lat_lon_alt
src/lib/world_magnetic_model
src/lib/atmosphere
src/lib/ringbuffer
```

- `src/modules/ekf2/EKF/` — the estimator core (`ekf.cpp`, prediction, covariance, fusion, terrain), every aid
  source, the IMU down-sampler, the output predictor, the bias estimators, the EKF-GSF yaw estimator
  (`yaw_estimator/`), the committed SymForce output (`python/ekf_derivation/generated/*.h`,
  `yaw_estimator/derivation/generated/*.h`) and the SymForce derivation that produces it.
- `src/lib/{matrix,mathlib,geo,lat_lon_alt,world_magnetic_model,atmosphere,ringbuffer}` — the libraries the core
  includes; `world_magnetic_model` holds the declination, inclination and field strength tables.

The directories also contain what the build does not use: the sources of the options that are off, upstream's unit
tests, `CMakeLists.txt` files, headers the core does not include, the SymForce, WMM-table and tuning scripts, and
the EKF documentation PDFs. Taking whole directories keeps the update a copy of a fixed list, and every
`CONFIG_EKF2_*` option except auxiliary global position (which needs PX4's parameter and uORB headers) has its
sources here.

A build compiles an explicit list of sources, never a glob (the unit tests and most sources of options that are
off do not compile in this configuration): the 28 `.cpp` files of the configuration below,

```
control.cpp covariance.cpp ekf.cpp ekf_helper.cpp estimator_interface.cpp height_control.cpp position_fusion.cpp
terrain_control.cpp velocity_fusion.cpp wind.cpp yaw_fusion.cpp
aid_sources/{fake_height_control,fake_pos_control,ZeroGyroUpdate,ZeroVelocityUpdate}.cpp
aid_sources/airspeed/airspeed_fusion.cpp aid_sources/drag/drag_fusion.cpp aid_sources/sideslip/sideslip_fusion.cpp
aid_sources/barometer/baro_height_control.cpp aid_sources/gnss/{gnss_checks,gnss_height_control,gps_control}.cpp
aid_sources/magnetometer/{mag_control,mag_fusion}.cpp bias_estimator/bias_estimator.cpp
imu_down_sampler/imu_down_sampler.cpp output_predictor/output_predictor.cpp yaw_estimator/EKFGSF_yaw.cpp
```

(under `src/modules/ekf2/EKF/`; `covariance.cpp` from `optimizations/`), plus `src/lib/geo/geo.cpp`,
`src/lib/lat_lon_alt/lat_lon_alt.cpp`, `src/lib/world_magnetic_model/geo_mag_declination.cpp` and
`src/lib/atmosphere/atmosphere.cpp`, with `-include shim/ekf2_adsbee_config.h` and the include paths `shim`, `src`,
`src/lib`, `src/lib/matrix`, `src/modules/ekf2/EKF`, `src/modules/ekf2/EKF/aid_sources` and
`src/modules/ekf2/EKF/python`. Compile them with `-fno-strict-aliasing`, as PX4 does
(`cmake/px4_add_common_flags.cmake`): `StateSample::vector()`
(`src/modules/ekf2/EKF/python/ekf_derivation/generated/state.h`) reinterpret_casts the state struct to a
`matrix::Vector`, and every prediction and fusion step goes through it. Without the flag, GCC warns
(`-Wstrict-aliasing`, an error under ESP-IDF's `-Werror`) and may reorder the state's loads and stores at `-O2`/`-Os`;
don't silence the warning instead. As for `opendroneid-core-c`, that build glue goes in the CMakeLists of the code
that uses the estimator, not in this folder.

## Configuration

PX4 selects the EKF2 features at build time with Kconfig (`CONFIG_EKF2_*`). `shim/ekf2_adsbee_config.h` holds
that choice, with the reason for each option:

- **On:** GNSS (with the EKF-GSF yaw estimator), barometer, magnetometer, wind, terrain, and airspeed, sideslip and
  drag (compiled in for the yaw estimator's true airspeed; none of them fuses anything here).
- **Off:** barometer compensation, dual-antenna GNSS yaw, gravity, external vision, optical flow, range finder,
  auxiliary velocity, auxiliary global position, ranging beacon.

The magnetometer and wind options must match the state vector of the committed SymForce output, which has both
(PX4 regenerates it when either is off). Terrain is on although there is no range finder or optical flow, which
PX4's Kconfig does not offer: the magnetometer's 3-axis fusion only starts after its in-flight field alignment, and
that alignment needs the terrain handling's height of the last ground contact. The terrain estimate itself is never
valid in this configuration. Airspeed is on for the EKF-GSF yaw estimator: only its code gives the yaw estimator the
true airspeed it needs to compensate the centripetal acceleration in fixed-wing turns (`ekf2_gsf_tas` in flight
when `fixed_wing` is set, default 15 m/s, e.g. the GNSS ground speed written each epoch; without `fixed_wing`
nothing changes). It needs sideslip and wind (Kconfig) and, in v1.18.0, drag to compile. There is no airspeed
sensor, and synthetic sideslip (`ekf2_fuse_beta`) and drag (`ekf2_drag_ctrl`) fusion stay off. What is fused is chosen at run time through the estimator's parameters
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

## Covariance prediction (`optimizations/`, not upstream)

The build compiles `optimizations/covariance.cpp` instead of upstream's `src/modules/ekf2/EKF/covariance.cpp`.
It is upstream's file with one call changed: `sym::PredictCovariance`, the SymForce output (straight-line code too
large for the ESP32-S3's instruction cache), becomes `adsbee_cov::PredictCovarianceInPlace`
(`predict_covariance_in_place.h`), which computes the same result in place from the same expressions.

- `predict_covariance_blocks.h` is generated by `extract_blocks.py` from upstream's
  `python/ekf_derivation/generated/predict_covariance.h`. The script fails if that code no longer has the structure
  the kernel relies on, or if `optimizations/covariance.cpp` differs from upstream's beyond the include and the call.
- `test/test_predict_covariance_in_place.cc` (in the ADSBee 1090 host tests) compares the kernel with
  `sym::PredictCovariance` bit for bit on random inputs.

## What is intentionally omitted

- The PX4 module glue (`src/modules/ekf2/*.cpp`: `EKF2.cpp`, `EKF2Selector.*`, parameter definitions, Kconfig):
  it needs PX4's build system and uORB. The core is driven directly through its `Ekf` class.
- The module's tests and replay data (`src/modules/ekf2/test/`).

## Updating

From `firmware/modules/px4-ekf2`, with `TAG` the new PX4 tag:

```sh
TAG=v1.18.0
PATHS="src/modules/ekf2/EKF src/lib/matrix src/lib/mathlib src/lib/geo src/lib/lat_lon_alt src/lib/world_magnetic_model src/lib/atmosphere src/lib/ringbuffer"
TMP=$(mktemp -d)
git clone --depth 1 --branch $TAG --filter=blob:none --sparse https://github.com/PX4/PX4-Autopilot.git $TMP/px4 &&
git -C $TMP/px4 sparse-checkout set $PATHS src/modules/ekf2 msg &&
rm -rf src LICENSE &&
(cd $TMP/px4 && tar -cf - $PATHS LICENSE) | tar -xf - &&
git -C $TMP/px4 rev-parse HEAD    # the commit to note above
```

Then, with the tag still in `$TMP/px4`: update the tag and commit above; diff the shim structs against
`$TMP/px4/msg/EstimatorAidSource{1,2,3}d.msg` and the options against `$TMP/px4/src/modules/ekf2/Kconfig`; compare
the source list with the tag's `src/modules/ekf2/CMakeLists.txt` and `src/modules/ekf2/EKF/CMakeLists.txt` (and
those of its subfolders) for the options that are on. If the core starts including a file from another `src/lib`
directory, add that directory to `PATHS` and to the list above. Finish with `rm -rf $TMP`. Do not edit files under
`src/`: keep adsbee changes in `shim/`, `optimizations/` or in the code that calls the core.

Then bring `optimizations/` up to date: port upstream's changes to `src/modules/ekf2/EKF/covariance.cpp` into
`optimizations/covariance.cpp` (`git diff` of the upstream file shows them), regenerate the blocks and run the
ADSBee 1090 host tests, which must pass:

```sh
python3 optimizations/extract_blocks.py src/modules/ekf2/EKF/python/ekf_derivation/generated/predict_covariance.h optimizations/predict_covariance_blocks.h
```

If the state vector size changes, the sizes in `predict_covariance_in_place.h` and the test change with it.
