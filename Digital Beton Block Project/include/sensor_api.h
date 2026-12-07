#pragma once
#include <Arduino.h>
#include <vector>
#include "data_conversion.h"
#include "INA219.h"

enum class SensorStatusCode : uint8_t 
{
    OK = 0,            // Sensor working normally
    NOT_INITIALIZED,   // Sensor not yet initialized
    INIT_FAIL,         // Failed during initialization
    NO_RESPONSE,       // No ACK or connection
    CONFIG_ERROR,      // Configuration step failed
    READ_ERROR,        // Data read failed or CRC invalid
    TIMEOUT,           // Communication timeout
    UNKNOWN_ERROR,      // Generic fallback
    INTERVAL_ERROR    // Sampling interval too short
};

struct SensorStatus {
    SensorStatusCode ina219;

    bool all_ok() const {
        return (ina219 == SensorStatusCode::OK);
    }
};

struct SensorRawReadings {
    INA219Readings ina219;
};

struct SensorConvertedReadings {
    INA219ConvertedData ina219;
};

struct MathFunctionsResults {
    StateOfChargeCalculation stateOfChargePercent;
    BatteryOperatingTimeCalculation batteryOperatingTime;
};

class SensorData
{
public:
    std::vector<std::pair<INA219ConvertedData, unsigned long>> BufferSOCalculation;
    std::vector<std::pair<INA219ConvertedData, unsigned long>> BufferBatteryTimeCalculation;
};

class SensorAPI 
{
public:
    SensorStatus status; // stored as a member variable
    SensorData sensorData; // stored as a member variable
    SensorRawReadings raw_data;
    SensorConvertedReadings converted_data;
    MathFunctionsResults math_results;

    // Initialize and configure all sensors
    bool begin(); // Initialize all sensors
    bool configure(); // Configure all sensors

    SensorRawReadings ReadINA219Sensor(unsigned long sensorTimestamp_ms);
    MathFunctionsResults CalcSOC_Battery();
    MathFunctionsResults CalcBatteryOperatingTime();

    void printINA219Sensors(const INA219ConvertedData& conv);
    void printMathFunctionResults();
};
