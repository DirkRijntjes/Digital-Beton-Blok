#pragma once
#include <Arduino.h>
#include <vector>
#include "data_conversion.h"
#include "INA219.h"
#include "filament_counter.h"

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
    SensorStatusCode hx711;
    SensorStatusCode encoder;

    bool all_ok() const {
        return (ina219 == SensorStatusCode::OK) &&
        (hx711 == SensorStatusCode::OK) &&
        (encoder == SensorStatusCode::OK);
    }
};

struct EncoderConvertedData {
    int32_t position_counts = 0;
    float distance_mm = 0.0f;
    float speed_mm_s = 0.0f;
};

struct SensorConvertedReadings {
    INA219ConvertedData ina219;
    float hx711;
    EncoderConvertedData encoder;
};

class SensorData
{
public:
    std::vector<std::pair<INA219ConvertedData, unsigned long>> ina219Buffer;
    std::vector<std::pair<float, unsigned long>> hx711Buffer;
    std::vector<std::pair<EncoderConvertedData, unsigned long>> encoderBuffer;
};

class SensorAPI 
{
public:
    SensorStatus status; // stored as a member variable
    SensorData sensorData; // stored as a member variable
    SensorConvertedReadings converted_data;
    int32_t previousEncoderCounts = 0;
    unsigned long previousEncoderTimestamp_ms = 0;
    bool hasPreviousEncoderSample = false;

    // Initialize and configure all sensors
    bool begin(); // Initialize all sensors
    bool configure(); // Configure all sensors

    void ReadINA219Sensor(unsigned long sensorTimestamp_ms);
    bool ReadHX711Sensor(unsigned long sensorTimestamp_ms);
    bool ReadEncoderSensor(unsigned long sensorTimestamp_ms);

    void printINA219Sensors(const INA219ConvertedData& conv);
    void printHX711Sensor(float reading);
    void printEncoderSensor(const EncoderConvertedData& reading);
};
