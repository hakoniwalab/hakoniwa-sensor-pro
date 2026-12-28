# hakoniwa-sensor-pro

[![consistency](https://github.com/hakoniwalab/hakoniwa-sensor-pro/actions/workflows/consistency.yml/badge.svg?branch=main)](https://github.com/hakoniwalab/hakoniwa-sensor-pro/actions/workflows/consistency.yml) [![release-tests](https://github.com/hakoniwalab/hakoniwa-sensor-pro/actions/workflows/release-tests.yml/badge.svg?branch=main)](https://github.com/hakoniwalab/hakoniwa-sensor-pro/actions/workflows/release-tests.yml)

Hakoniwa Lab's sensor implementation for simulation, distributed as binaries, with the tests that check it against its specification.

## What this is

Robots and vehicles in a simulation need sensor readings that behave like real ones: noisy, biased, drifting, delayed, quantised, saturating. This implementation produces them. It is designed so that each error effect a sensor datasheet describes can be set from the datasheet values, one by one, and turned off one by one.

It is one implementation of the public sensor interface [hakoniwa-sensor-adapter](https://github.com/hakoniwalab/hakoniwa-sensor-adapter) (MIT). A host that uses the interface, such as [hakoniwa-robot-runtime](https://github.com/hakoniwalab/hakoniwa-robot-runtime), selects it by its name, `hakoniwa`, in place of the true-value reference implementation that comes with the interface. The host gives each sensor the true value from its physics engine every step; the implementation returns the measured value.

## Specification

**The external specification is in hakoniwa-sensor-adapter, not here.** It defines, with numbered requirements, what every implementation of the interface must do: what each sensor measures, its error model, its configuration and its outputs ([docs/spec](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/README.md)). This repository holds the implementation's binaries and the tests that check them against that specification.

## Supported sensors

| Sensor | Interface (hakoniwa-sensor-adapter) | Specification | Error effects |
|---|---|---|---|
| Joint: encoder, joint torque | `joint_sensor_adapter.hpp` | [joint.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/joint.md) (`JNT-ADP-*`) | resolution (counts), offset, cyclic error, backlash, stiffness, noise, delay, velocity from differences, torque from a sensor or from motor current |
| Force-torque (6 axes) | `force_torque_sensor_adapter.hpp` | [force-torque.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/force-torque.md) (`FTS-ADP-*`) | delay, low-pass filter, nonlinearity, scale error and crosstalk, bias, drift, noise, resolution, range and overload, tare |
| Touch: button, bumper, contact surface | `touch_sensor_adapter.hpp` | [touch.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/touch.md) (`TCH-ADP-*`) | none: pressed or released by thresholds on the travel or the force, with hysteresis and a sampling period (the interface's reference implementation) |
| IMU: gyroscope, accelerometer | `imu_sensor_adapter.hpp` | [gyro.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/gyro.md), [accelerometer.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/accelerometer.md) (`SEN-GYR-*`, `SEN-ACC-*`) | scale error and cross-axis sensitivity, filter, delay, offset, noise, drift (three models), resolution, saturation |
| Magnetometer | `mag_sensor_adapter.hpp` | [magnetometer.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/magnetometer.md) (`SEN-MAG-*`) | hard and soft iron, noise, drift, resolution, range |
| Barometer | `baro_sensor_adapter.hpp` | [barometer.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/barometer.md) (`SEN-BAR-*`) | standard atmosphere, offset, noise, drift, delay, resolution, range |
| GNSS | `gps_sensor_adapter.hpp` | [gps.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/gps.md) (`SEN-GPS-*`) | position and velocity noise, slowly varying error, delay, reported accuracy |
| 2D and 3D LiDAR | `lidar_sensor_adapter.hpp` | [lidar.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/lidar.md) (`RIS-LID-*`) | rotating or instant scan, accuracy per range band, resolution, range, no return |
| Rangefinder (beam or cone) | `rangefinder_sensor_adapter.hpp` | [rangefinder.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/rangefinder.md) (`RIS-RNG-*`) | accuracy, resolution, range, no return |
| Depth camera (rays or rendering) | `camera_sensor_adapter.hpp` | [depth-camera.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/depth-camera.md) (`RIS-DEP-*`) | accuracy, resolution, range, no return |
| RGB camera (single and stereo) | `camera_sensor_adapter.hpp` | [rgb-camera.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/rgb-camera.md) (`RIS-RGB-*`) | per-channel noise |

The common rules (sampling period, random numbers and reset, configuration) are in the specification's [README](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/README.md) (`RIS-COM-*`) and [drone-common.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/drone-common.md) (`SEN-COM-*`). Every error effect is optional: a sensor with none configured returns the true value on its sampling period.

## Getting the binaries

Each [release](https://github.com/hakoniwalab/hakoniwa-sensor-pro/releases) has one archive per platform, `hakoniwa-sensor-pro-<version>-<platform>.zip`, with its SHA-256 in `.zip.sha256`:

| In the archive | Contents |
|---|---|
| `lib/` | `libhakoniwa_mujoco_sensors_adapters.a` (joint, force-torque, touch, LiDAR, rangefinder, depth and RGB cameras; the `hakoniwa` implementation entry), `libhakoniwa_imu_gnss_sensor_adapters.a` and `libhakoniwa_imu_gnss_sensor_models.a` (IMU, magnetometer, barometer, GNSS), the MuJoCo parts (`libhakoniwa_mujoco_sensors_mujoco.a`, the ray caster; `libhakoniwa_mujoco_sensors_renderer.a`, the image renderer) the external sensor plugin (`hakoniwa_mujoco_sensors_plugin.so`) and the implementation as a shared library (`hakoniwa_sensor_pro.so`; see [Opening by name](#opening-by-name)) |
| `include/` | the public headers of the implementation |
| `MANIFEST.json` | the source revisions, the toolchain and the SHA-256 of every file |
| `LICENSE`, `LICENSE.md`, `LICENSE-ja.md`, `LICENSE-tests`, `THIRD_PARTY_NOTICES.md` | the license of the binaries and the third-party notices |

### Supported environments

| Platform | Archive | Built and tested on | Compiler |
|---|---|---|---|
| macOS, Apple silicon | `macos-arm64` | macOS 27.2 | Apple clang 21 |
| Ubuntu, x86-64 (also under WSL2 on Windows) | `linux-x64` | Ubuntu 24.04 | GCC 13 |
| Windows, x86-64 | `windows-x64` | Windows 11 | [Zig](https://ziglang.org) 0.17.1 (`x86_64-windows-gnu`, libc++) |

On Windows (from 1.2.0; the `windows-x64` archives of earlier releases have been withdrawn):

- The shared libraries are named `.dll` instead of `.so`; the static libraries are `lib*.a` as on the other platforms.
- The static libraries are for programs built with Zig. They cannot be linked with those of Visual Studio or GCC.
- `hakoniwa_sensor_pro.dll` is for hosts built with Zig too: the loader refuses it in a host built with another C++ standard library.
- The plugin needs a Hakoniwa core whose libraries are DLLs (`assets.dll`, `hako.dll`; tested with one built with Zig), `mujoco.dll` and `glfw3.dll`, beside the program or on `PATH`. `mujoco.dll` needs the Microsoft Visual C++ Redistributable.
- The release tests load the plugin and run its sensors. Writing PDUs from it into a running Hakoniwa simulation has not been checked on Windows.

The libraries are C++17. A host also needs, for the MuJoCo parts, the MuJoCo version below, and for the image renderer (RGB and rendered depth cameras) OpenGL and GLFW 3.3 or later.

Built with the MuJoCo version in [MUJOCO_VERSION.txt](MUJOCO_VERSION.txt) (the implementation's own, synchronised with the tests). The MuJoCo parts (`libhakoniwa_mujoco_sensors_mujoco.a`, `libhakoniwa_mujoco_sensors_renderer.a`, the plugin, `hakoniwa_sensor_pro.so`) must be used with that version; the other libraries do not use MuJoCo. Each archive's `MANIFEST.json` names the MuJoCo library it was built with.

The plugin carries no library search path: a host that loads it supplies the Hakoniwa core libraries (`libassets`), MuJoCo and GLFW. What the plugin needs at load time is recorded in each archive's `MANIFEST.json` under `runtime_dependencies`, read from the binary itself: the shared libraries it names and the Hakoniwa core functions it imports (a core that has all of them is needed; for example `hako_asset_simulation_state` is missing from older cores). PDU output and services call the core only when the host passes `pdu_config_path` or `service_config_dir`; without them no core function is called, but `libassets` must still be found to load the plugin. The static libraries in `lib/` need no Hakoniwa core.

### Linking

A host links the static libraries and registers the implementation through the interface's implementation entry (`hakoniwa-sensor-adapter`'s `sensor_adapter_implementation.hpp`, `HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(hakoniwa)`). The entry is in `libhakoniwa_mujoco_sensors_adapters.a` and refers to the IMU, magnetometer, barometer and GNSS parts, so these three libraries always go together, in this order:

| Library | Needed |
|---|---|
| `libhakoniwa_mujoco_sensors_adapters.a` | always (the implementation entry) |
| `libhakoniwa_imu_gnss_sensor_adapters.a` | always |
| `libhakoniwa_imu_gnss_sensor_models.a` | always |
| `libhakoniwa_mujoco_sensors_mujoco.a` | for the fast ray caster (below); needs MuJoCo |
| `libhakoniwa_mujoco_sensors_renderer.a` | for rendered depth and RGB cameras; needs MuJoCo, OpenGL and GLFW |

The force-torque vibration model is registered through the host model entry, `HAKO_SENSOR_HOST_MODEL_ENTRY(hakoniwa)`, in the same libraries. Hosts that build from configuration take the list as is, for example `HAKO_URBAN_SENSOR_LIBRARIES` in hakoniwa-urban-mobility or `HAKO_ROBOT_ARM_SENSOR_LIBRARIES` in hakoniwa-robot-arm; for hakoniwa-robot-runtime, see its sensor documentation.

**The interface version.** From 1.2.0 the implementation's table of sensors is version 2, which added the touch sensor. A host built with an older hakoniwa-sensor-adapter accepts version 1 only and refuses it: build the host with the interface revision in [config/sources.json](config/sources.json) or later. The external sensor plugin is not affected; it has no touch sensor.

### Opening by name

A host can also choose Sensor PRO in its configuration, without linking it. `lib/hakoniwa_sensor_pro.so` is the implementation as a shared library, for the interface's [implementation loader](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/implementation-loader.md) (`IML-*`):

```json
{
  "implementations": {
    "hakoniwa": "lib/hakoniwa_sensor_pro.so"
  }
}
```

It has the sensors, the force-torque vibration model and the fast ray caster for MuJoCo worlds. It does not have the image renderer: rendered depth and RGB cameras need `libhakoniwa_mujoco_sensors_renderer.a` or a renderer of the host.

- It needs MuJoCo to load, also when no sensor casts rays. The host supplies the library directory, as for the plugin.
- The host must be built with the same C++ standard library and settings. The loader compares them and refuses the library, with the reason, when they differ.
- It shows only its entry points, so it can be in one program with other implementations.

### Why `include/` has headers

A host does not need them. It uses the public interface, hakoniwa-sensor-adapter, and selects this implementation by its name, `hakoniwa`, as above.

The headers are there for the tests. The public tests check the binaries not only through the interface but also part by part: the error models and the delay line, the IMU, magnetometer, barometer and GNSS adapters created directly, and the ray caster's bounding volume hierarchy and thread pool. Those tests need the declarations of these parts to build against the released binaries, so that anyone can run the same tests on the binaries they received.

The contract a host can rely on is the interface. A host that calls these headers directly follows their changes, which each release lists under "Changes that need attention" (in 1.0.0, the namespace of the IMU, magnetometer, barometer and GNSS factory functions).

### Fast ray casting

LiDAR, rangefinders and ray-cast depth cameras cast their rays through the host's ray caster. `libhakoniwa_mujoco_sensors_mujoco.a` has a faster one for MuJoCo worlds, offered through the interface's ray caster provider ([ray-caster-provider.md](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/ray-caster-provider.md), `RCP-*`, provider version 2): entry `HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)`. It walks a bounding volume hierarchy of the world shared by all the sensors of the world and casts on several threads; the hits are those of MuJoCo's own `mj_ray` (hit or miss, the geom, the normal; distances within 1e-12 m). The number of threads is set per world (`RayCastWorldSetup::threads`, 0 = the host's CPU count; hakoniwa-robot-runtime: `sensors.ray_cast.threads`), and the environment variable `HAKO_RAY_CAST_THREADS` takes precedence. Threads change only the speed, never the values.

| | macOS arm64 | Linux x64, Windows x64 |
|---|---|---|
| Fast ray casting (hierarchy, threads) | yes | yes |
| Fast path for meshes and height fields | yes | yes |
| SIMD | yes (NEON) | not yet |

Measured on a MacBook Pro (M2 Pro, 12 cores, on AC power), in the Tokyo Metropolitan Government Building district world (128 × 1,800 rays, 36 columns at a time, 50 times), with release 1.0.0 and MuJoCo 3.16.0: 81.1 ms on 1 thread, 12.3 ms on 12 threads.

## License

- **The binaries** (release archives) **and the headers in `include/`**: free for personal use, academic research and education, non-commercial research and development, non-profit activities and, under conditions, demonstrations at exhibitions; for commercial use, or for use of the source code (including by research institutions), contact tmori@hakoniwa-lab.net. See [LICENSE.md](LICENSE.md) (English) and [LICENSE-ja.md](LICENSE-ja.md) (Japanese, which prevails).
- **The test sources, tools and documents** in this repository: MIT, see [LICENSE-tests](LICENSE-tests).
- **Third-party components** in the binaries: see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Tests

The tests check the binaries against the specification. There are two kinds, both built against the released binaries and public headers only:

- the implementation's own tests, copied unchanged ([config/synced-files.json](config/synced-files.json)) from the revisions the binaries are built from ([config/sources.json](config/sources.json)): `tests/sensors/`, `tests/imu-gnss/`;
- tests written in this repository from the public specification: `tests/public/` (requirements no copied test covered, and the external sensor plugin through its C boundary) and `tests/binary/` (checks of the binary set itself).

| Stage | What it checks |
|---|---|
| Sensor model | Each sensor's error model behind the interface, with the true values given by the test: hand-computed examples, statistics of the noise and drift, boundaries of rounding and ranges, seeds and reset, configuration errors |
| On a MuJoCo model | The sensors on a small MuJoCo world written in the test: rays against walls and floors, forces and joint torques of a hanging tool, rendered images against rays |
| External plugin | The shipped plugin loaded through its C boundary only: entry and version, errors, lifecycle (create, start, step, stop, restart, reset, destroy) and step times. The boundary has no call that returns a measurement, so the measured values are checked by the stages above, not here |

The IMU, magnetometer, barometer and GNSS tests use the model classes directly, through the public headers in `include/hakoniwa/imu_gnss_sensors/` (declarations only).

How to run them: [docs/running-tests.md](docs/running-tests.md). In short, with the release archive extracted beside this repository:

```bash
python3 tools/run-tests.py --dist ../hakoniwa-sensor-pro-1.2.0-macos-arm64 --mujoco-root ../mujoco-$(cat MUJOCO_VERSION.txt)
```

### Test status

The result of the last run on each platform, by sensor and stage (written by `tools/run-tests.py`):

<!-- test-status:begin -->

### linux-x64

- Run: 2026-12-28 09:55 UTC — 329 of 329 tests passed
- Binary set built 2026-12-28T09:52:43Z from implementation `0d07b7dc`, interface (hakoniwa-sensor-adapter) `5404d9e4`
- Toolchain: c++ (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0
- Binary set: MANIFEST.json sha256 `6ec0f404ed3594972978fbf314ffde8606f235daf2cd914004b326243a119bed` (every file checked against it before the run)

| Sensor | Sensor model | On a MuJoCo model | External plugin |
|---|---|---|---|
| Joint | 18 / 18 | 2 / 2 | — |
| Force-torque | 70 / 70 | 5 / 5 | — |
| Touch | 10 / 10 | — | — |
| IMU | 34 / 34 | — | — |
| Magnetometer | 7 / 7 | — | — |
| Barometer | 17 / 17 | — | — |
| GNSS | 16 / 16 | — | — |
| 2D/3D LiDAR | 16 / 16 | 2 / 2 | — |
| Rangefinder | 8 / 8 | 2 / 2 | — |
| Depth camera | 9 / 9 | 4 / 4 | — |
| RGB camera | 10 / 10 | 1 / 1 | — |
| Common | 79 / 79 | 16 / 16 | 6 / 6 |

Passed / run. Common: the implementation descriptor, the MuJoCo ray caster and image renderer, and mounting.

### macos-arm64

- Run: 2026-12-28 08:54 UTC — 329 of 329 tests passed
- Binary set built 2026-12-28T08:53:52Z from implementation `0d07b7dc`, interface (hakoniwa-sensor-adapter) `5404d9e4`
- Toolchain: Apple clang version 21.0.0 (clang-2100.4.1.1)
- Binary set: MANIFEST.json sha256 `26240703737898c7fca2351e4ad43dc3e1fe9b3ee16859ea4441ebd4d49adce7` (every file checked against it before the run)

| Sensor | Sensor model | On a MuJoCo model | External plugin |
|---|---|---|---|
| Joint | 18 / 18 | 2 / 2 | — |
| Force-torque | 70 / 70 | 5 / 5 | — |
| Touch | 10 / 10 | — | — |
| IMU | 34 / 34 | — | — |
| Magnetometer | 7 / 7 | — | — |
| Barometer | 17 / 17 | — | — |
| GNSS | 16 / 16 | — | — |
| 2D/3D LiDAR | 16 / 16 | 2 / 2 | — |
| Rangefinder | 8 / 8 | 2 / 2 | — |
| Depth camera | 9 / 9 | 4 / 4 | — |
| RGB camera | 10 / 10 | 1 / 1 | — |
| Common | 79 / 79 | 16 / 16 | 6 / 6 |

Passed / run. Common: the implementation descriptor, the MuJoCo ray caster and image renderer, and mounting.

### windows-x64

- Run: 2026-12-28 09:57 UTC — 329 of 329 tests passed
- Binary set built 2026-12-28T09:55:03Z from implementation `0d07b7dc`, interface (hakoniwa-sensor-adapter) `5404d9e4`
- Toolchain: Zig 0.17.1 (x86_64-windows-gnu, libc++)
- Binary set: MANIFEST.json sha256 `2bafc13a6bbaf2b6c781cd72c710eb7a5833027bf22cb99d3d125f579bfcb161` (every file checked against it before the run)

| Sensor | Sensor model | On a MuJoCo model | External plugin |
|---|---|---|---|
| Joint | 18 / 18 | 2 / 2 | — |
| Force-torque | 70 / 70 | 5 / 5 | — |
| Touch | 10 / 10 | — | — |
| IMU | 34 / 34 | — | — |
| Magnetometer | 7 / 7 | — | — |
| Barometer | 17 / 17 | — | — |
| GNSS | 16 / 16 | — | — |
| 2D/3D LiDAR | 16 / 16 | 2 / 2 | — |
| Rangefinder | 8 / 8 | 2 / 2 | — |
| Depth camera | 9 / 9 | 4 / 4 | — |
| RGB camera | 10 / 10 | 1 / 1 | — |
| Common | 79 / 79 | 16 / 16 | 6 / 6 |

Passed / run. Common: the implementation descriptor, the MuJoCo ray caster and image renderer, and mounting.

<!-- test-status:end -->

### Requirement traceability

Every requirement of the specification, how it is checked, and the result on each platform. A test names the requirements it checks in its source (`[FTS-ADP-120]`); the IMU, magnetometer, barometer and GNSS tests carry a test ID in their name (`T_GYR_U2_020_Yaw90`) that the [test design](https://github.com/toppers/hakoniwa-drone-core/tree/main/docs/architecture/aircraft/sensor) links to the requirements. Requirements met by the host (for example the mounting pose, or the connection to an autopilot) are not the implementation's and are listed apart. The full table, requirement by requirement: [docs/traceability.md](docs/traceability.md).

<!-- traceability:begin -->

| Specification | Requirements | Tested | Passed | Not tested here: reason |
|---|---:|---:|---:|---|
| [Common (rangefinder, LiDAR, depth and RGB cameras)](docs/traceability.md#common-rangefinder-lidar-depth-and-rgb-cameras) | 22 | 9 | 9 | Hakoniwa Lab internal test 13 |
| [Rangefinder](docs/traceability.md#rangefinder) | 7 | 7 | 7 | — |
| [LiDAR](docs/traceability.md#lidar) | 14 | 14 | 14 | — |
| [Depth camera](docs/traceability.md#depth-camera) | 8 | 8 | 8 | — |
| [RGB camera](docs/traceability.md#rgb-camera) | 9 | 9 | 9 | — |
| [Force-torque sensor](docs/traceability.md#force-torque-sensor) | 33 | 33 | 33 | — |
| [Force-torque vibration (host model)](docs/traceability.md#force-torque-vibration-host-model) | 42 | 42 | 42 | — |
| [Joint sensor](docs/traceability.md#joint-sensor) | 27 | 27 | 27 | — |
| [Touch sensor](docs/traceability.md#touch-sensor) | 12 | 12 | 12 | — |
| [IMU, magnetometer, barometer and GNSS: common](docs/traceability.md#imu-magnetometer-barometer-and-gnss:-common) | 74 | 29 | 29 | retired 1, host requirement 29, checked by each sensor's tests 8, Hakoniwa Lab internal test 6, code review 1 |
| [Gyroscope](docs/traceability.md#gyroscope) | 25 | 20 | 20 | host requirement 4, code review 1 |
| [Accelerometer](docs/traceability.md#accelerometer) | 41 | 25 | 25 | host requirement 15, code review 1 |
| [Magnetometer](docs/traceability.md#magnetometer) | 44 | 23 | 23 | host requirement 20, code review 1 |
| [Barometer](docs/traceability.md#barometer) | 41 | 28 | 28 | host requirement 13 |
| [GPS](docs/traceability.md#gps) | 42 | 29 | 29 | host requirement 13 |
| [Ray caster provider](docs/traceability.md#ray-caster-provider) | 23 | 16 | 16 | host requirement 2, not offered 5 |

Passed: tested requirements whose tests all passed on every platform. The reason for each requirement not tested here is in [docs/traceability.md](docs/traceability.md).

<!-- traceability:end -->

## What these results do not show

- They are tests of the sensor models. How the sensors behave mounted on a robot in a running simulation is shown by the hosts; for a robot arm, see the [comparison with Gazebo](https://github.com/hakoniwalab/hakoniwa-robot-runtime/blob/main/ros2/docs/gazebo-comparison/README.md) (SO-101 with ROS 2, ros2_control and MoveIt; an overhead 3D LiDAR and a wrist force-torque sensor of this implementation, without noise).
- The effect of sensor errors on a controller's behaviour (for example on a robot arm's control) has not been evaluated.
- Characteristics a datasheet lists but the specification does not model (temperature, vibration inside the sensor, and the others each specification lists under "Not modelled") are not reproduced.

## For maintainers

| Tool | What it does |
|---|---|
| `tools/sync.py` | Copies the tests, fixtures and headers listed in [config/sync.json](config/sync.json) from the private sources at the revisions in [config/sources.json](config/sources.json). `--check` reports files that differ |
| `tools/build-binaries.py` | Builds the binary set into `dist/<platform>/` from checkouts at those revisions |
| `tools/package.py` | Makes the release archive `dist/hakoniwa-sensor-pro-<version>-<platform>.zip` and its `.sha256` |
| `tools/regenerate.py` | Rewrites the test status and the traceability from `results/*.json` without running tests; `--check` (run by CI) reports a difference |
| `tools/run-tests.py --update-repository` | Builds and runs the tests against a binary set and writes the results into `results/`, [docs/traceability.md](docs/traceability.md) and this README |

To move to new revisions: change [config/sources.json](config/sources.json), then run `sync.py`, `build-binaries.py`, `run-tests.py --update-repository` and `package.py`.
