#pragma once

#include <memory>
#include <string>

#include "hakoniwa/sensor_adapter/touch_sensor_adapter.hpp"

namespace hakoniwa::mujoco_sensors {

/**
 * @brief Touch sensor adapter (a button, a bumper or a contact surface): docs/spec/touch.md of
 * hakoniwa-sensor-adapter. It is the reference implementation of that repository.
 *
 * setup.config_path is a JSON touch sensor definition: type "touch", update_rate, measure
 * ("travel" [m] or "force" [N]) and threshold {press, release}.
 * The adapter does not depend on MuJoCo. Returns nullptr and sets error on failure.
 */
std::unique_ptr<sensor_adapter::ITouchSensorAdapter> create_touch_sensor_adapter(
    const sensor_adapter::TouchAdapterSetup& setup, std::string& error);

}  // namespace hakoniwa::mujoco_sensors
