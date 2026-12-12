# IMU, magnetometer, barometer and GNSS baseline

Stage 0 of [docs/drone-pro-sensors-copy-plan-ja.md](../../../docs/drone-pro-sensors-copy-plan-ja.md).

- `<case>-<motion>.txt`: every updated sample of the "hakoniwa" implementation's IMU (gyro and accelerometer), magnetometer, barometer and GNSS, one per line, numbers in hexadecimal floating point (`%a`), so a comparison is bit for bit. Written by `record_imu_gnss_baseline` ([test/imu_gnss_baseline](../../imu_gnss_baseline)); compared by `test_imu_gnss_baseline`.
- Cases: `full` (every error effect on: `imu-full.json`, `mag-baro-gps-full.json`) and `small-range` (`imu-small-range.json`, only the range set; with `mag-baro-gps-full.json`). Motions: static, rotation, acceleration, vibration; 2 s at a 1 ms physics step; fixed seeds 9201–9204.
- `config/`: the same files as `src/imu_gnss/sensors/config` (`imu-full.json`, `imu-small-range.json`, `mag-baro-gps-full.json`).
- Recorded 2026-12-12 on macOS arm64 (Release), before the sources were taken into `src/imu_gnss`; two recordings were identical, and the build from `src/imu_gnss` reproduces it bit for bit. It now guards the IMU/GNSS outputs against unintended changes.

To record again: build with `HAKO_MUJOCO_SENSORS_BUILD_TESTS=ON`, then

```bash
<build>/record_imu_gnss_baseline test/data/imu-gnss-baseline/config test/data/imu-gnss-baseline
```
