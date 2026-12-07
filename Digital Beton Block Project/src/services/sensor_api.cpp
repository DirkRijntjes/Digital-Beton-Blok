#include "sensor_api.h"

bool SensorAPI::begin() {
    bool system_start = true; // Indicate system start for I2C driver

    status.ina219 = SensorStatusCode::NOT_INITIALIZED;

    if (!initializeINA219Sensors(system_start)) {
        Serial.println("INA219 failed!");
        status.ina219 = SensorStatusCode::INIT_FAIL;
    } else {
        Serial.println("INA219 initialized successfully.");
        status.ina219 = SensorStatusCode::OK;
    }
    Serial.println("Sensor initialization complete.");
    return status.all_ok();
}

bool SensorAPI::configure() 
{
    if(!configureINA219Sensors()) {
        status.ina219 = SensorStatusCode::CONFIG_ERROR;
    } 
    return status.all_ok();
}


SensorRawReadings SensorAPI::ReadINA219Sensor(unsigned long sensorTimestamp_ms) {
    raw_data.ina219 = getINA219SensorReadings(); // Get INA219 readings

    INA219ConvertedData converted = convertINA219Readings(raw_data.ina219);
    converted_data.ina219 = converted;

    auto& socBuffer = sensorData.BufferSOCalculation;
    auto& batteryBuffer = sensorData.BufferBatteryTimeCalculation;
    socBuffer.emplace_back(converted, sensorTimestamp_ms);
    batteryBuffer.emplace_back(converted, sensorTimestamp_ms);

    constexpr size_t maxSamples = 256;
    if (socBuffer.size() > maxSamples) {
        socBuffer.erase(socBuffer.begin());
    }
    if (batteryBuffer.size() > maxSamples) {
        batteryBuffer.erase(batteryBuffer.begin());
    }

    return raw_data;
}

MathFunctionsResults SensorAPI::CalcSOC_Battery() {
    math_results.stateOfChargePercent = calculateStateOfChargePercent(sensorData.BufferSOCalculation);
    return math_results;
}

MathFunctionsResults SensorAPI::CalcBatteryOperatingTime() {
    math_results.batteryOperatingTime = calculateBatteryOperatingTime(sensorData.BufferBatteryTimeCalculation);
    return math_results;
}


void SensorAPI::printINA219Sensors(const INA219ConvertedData& conv){
        ::printINA219Sensors(conv);         // Print INA219 readings (call global driver function)
}

void SensorAPI::printMathFunctionResults() {
    ::printMathFunctionResults();
}
