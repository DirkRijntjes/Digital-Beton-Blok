#include "data_conversion.h"
#include <cmath>

INA219ConvertedData convertINA219Readings(const INA219Readings& readings)
{
    INA219ConvertedData converted;
    for (int i = 0; i < 2; ++i) {
        converted.shuntvoltage[i] = static_cast<float>(readings.rawshuntvoltage[i]) * 0.01f;
        converted.busvoltage[i] = static_cast<float>(readings.rawbusvoltage[i]) * 0.001f;
        converted.current_mA[i] = static_cast<float>(readings.rawcurrent_mA[i]) / calProfile.currentDivider_mA;
        converted.power_mW[i] = static_cast<float>(readings.rawpower_mW[i]) * calProfile.powerMultiplier_mW;
        converted.loadvoltage[i] = converted.busvoltage[i] - (converted.shuntvoltage[i] / 1000.0f);

        converted.total_bus_voltage += converted.busvoltage[i];
        converted.total_shunt_voltage += converted.shuntvoltage[i];
        converted.total_load_voltage += converted.loadvoltage[i];
        converted.total_current_mA += converted.current_mA[i];
        converted.total_power_mW += std::abs(converted.power_mW[i]);
    }

    return converted;
}
