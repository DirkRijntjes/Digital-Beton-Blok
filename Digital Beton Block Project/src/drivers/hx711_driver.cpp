#include "config.h"
#include "hx711_driver.h"
#include "HX711.h"

namespace
{
HX711 scale;
}

bool initializeHX711Sensor()
{
    scale.begin(ProjectConfig::loadcell_dout_pin, ProjectConfig::loadcell_sck_pin);
    return scale.wait_ready_timeout(ProjectConfig::HX711_READY_TIMEOUT_MS);
}

bool configureHX711Sensor()
{
    scale.set_scale(ProjectConfig::HX711_SCALE_FACTOR);
    scale.tare(ProjectConfig::HX711_TARE_SAMPLES);
    return true;
}

bool getHX711Reading(float& reading)
{
    if (!scale.is_ready()) {
        return false;
    }

    reading = scale.get_units();
    return true;
}
