// SPDX-License-Identifier: GPL-3.0-or-later
#include <AP_HAL/AP_HAL.h>
#include <AP_Proximity/AP_Proximity.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <stdlib.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy gcs_dummy;

#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
class ProximityTest : public AP_Proximity {
public:
    void start() {
        params[0].type.set(int8_t(Type::VL53L7CX));
        init();
    }
};
static ProximityTest proximity;
static AP_SerialManager serial_manager;
static GCS_MAVLINK *link0;
#endif

void setup();
void loop();
void setup()
{
#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
    if (getenv("VL53L7CX_MAVLINK") != nullptr) {
        gcs().init();
        gcs().setup_console();
        link0 = gcs().chan(0);
        if (link0 == nullptr) {
            AP_HAL::panic("No MAVLink console");
        }
    } else {
        hal.console->printf("VL53L7CX: starting 8x8 ranging on I2C bus 0\n");
    }
    proximity.start();
#else
    hal.console->printf("Enable AP_PROXIMITY_VL53L7CX_ENABLED first\n");
#endif
}

void loop()
{
    hal.scheduler->delay(20);
#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
    proximity.update();
    static uint32_t last_ms;
    if (link0 != nullptr) {
        if (AP_HAL::millis() - last_ms >= 100) {
            last_ms = AP_HAL::millis();
            link0->send_proximity();
        }
        return;
    }
    if (AP_HAL::millis() - last_ms < 500) {
        return;
    }
    last_ms = AP_HAL::millis();
    hal.console->printf("%lu ms: %s\n", (unsigned long)last_ms,
        proximity.get_status() == AP_Proximity::Status::Good ? "Good" : "No data");
    for (uint8_t i = 0; i < proximity.get_obstacle_count(); i++) {
        float yaw, pitch, distance;
        if (proximity.get_obstacle_info(i, yaw, pitch, distance)) {
            hal.console->printf("  yaw %.1f pitch %.1f distance %.3f m\n", yaw, pitch, distance);
        }
    }
#endif
}
AP_HAL_MAIN();
