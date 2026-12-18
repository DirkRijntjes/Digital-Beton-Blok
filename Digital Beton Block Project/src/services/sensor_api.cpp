#include "sensor_api.h"
#include "hx711_driver.h"
#include "config.h"

bool SensorAPI::begin() {
    bool system_start = true; // Indicate system start for I2C driver

    status.ina219 = SensorStatusCode::NOT_INITIALIZED;
    status.hx711 = SensorStatusCode::NOT_INITIALIZED;
    status.encoder = SensorStatusCode::NOT_INITIALIZED;

    if (!initializeINA219Sensors(system_start)) {
        Serial.println("INA219 failed!");
        status.ina219 = SensorStatusCode::INIT_FAIL;
    } else {
        Serial.println("INA219 initialized successfully.");
        status.ina219 = SensorStatusCode::OK;
    }

    if (!initializeHX711Sensor()) {
        Serial.println("HX711 failed to initialize or did not become ready.");
        status.hx711 = SensorStatusCode::INIT_FAIL;
    } else {
        Serial.println("HX711 initialized successfully.");
        status.hx711 = SensorStatusCode::OK;
    }

    initializeFilamentCounter();
    Serial.println("Optical encoder initialized successfully.");
    status.encoder = SensorStatusCode::OK;

    Serial.println("Sensor initialization complete.");
    return status.all_ok();
}

bool SensorAPI::configure() 
{
    if (status.ina219 == SensorStatusCode::OK && !configureINA219Sensors()) {
        status.ina219 = SensorStatusCode::CONFIG_ERROR;
    } 

    if (status.hx711 == SensorStatusCode::OK && !configureHX711Sensor()) {
        status.hx711 = SensorStatusCode::CONFIG_ERROR;
    }
    return status.all_ok();
}


void SensorAPI::ReadINA219Sensor(unsigned long sensorTimestamp_ms) {
    INA219Readings rawReadings = getINA219SensorReadings();

    INA219ConvertedData converted = convertINA219Readings(rawReadings);
    converted_data.ina219 = converted;

    auto& buffer = sensorData.ina219Buffer;
    buffer.emplace_back(converted, sensorTimestamp_ms);

    constexpr size_t maxSamples = 256;
    if (buffer.size() > maxSamples) {
        buffer.erase(buffer.begin());
    }
}

bool SensorAPI::ReadHX711Sensor(unsigned long sensorTimestamp_ms)
{
    float reading;

    if (status.hx711 != SensorStatusCode::OK) {
        return false;
    }

    if (!getHX711Reading(reading)) {
        return false;
    }

    converted_data.hx711 = reading;

    auto& buffer = sensorData.hx711Buffer;
    buffer.emplace_back(reading, sensorTimestamp_ms);

    constexpr size_t maxSamples = 256;
    if (buffer.size() > maxSamples) {
        buffer.erase(buffer.begin());
    }

    return true;
}

bool SensorAPI::ReadEncoderSensor(unsigned long sensorTimestamp_ms)
{
    if (status.encoder != SensorStatusCode::OK) {
        return false;
    }

    int32_t counts = 0;
    if (!readFilamentEncoderCounts(counts)) {
        status.encoder = SensorStatusCode::READ_ERROR;
        Serial.println("Optical encoder count read failed.");
        return false;
    }

    EncoderConvertedData reading;
    reading.position_counts = counts;
    reading.distance_mm =
        static_cast<float>(counts) * ProjectConfig::PULLEY_CIRCUMFERENCE_MM /
        static_cast<float>(ProjectConfig::ENCODER_COUNTS_PER_REV);

    if (hasPreviousEncoderSample) {
        const unsigned long elapsed_ms =
            sensorTimestamp_ms - previousEncoderTimestamp_ms;
        if (elapsed_ms > 0) {
            const int32_t countDelta = counts - previousEncoderCounts;
            const float distanceDelta =
                static_cast<float>(countDelta) *
                ProjectConfig::PULLEY_CIRCUMFERENCE_MM /
                static_cast<float>(ProjectConfig::ENCODER_COUNTS_PER_REV);
            reading.speed_mm_s =
                distanceDelta * 1000.0f / static_cast<float>(elapsed_ms);
        }
    }

    previousEncoderCounts = counts;
    previousEncoderTimestamp_ms = sensorTimestamp_ms;
    hasPreviousEncoderSample = true;
    converted_data.encoder = reading;

    auto& buffer = sensorData.encoderBuffer;
    buffer.emplace_back(reading, sensorTimestamp_ms);
    constexpr size_t maxSamples = 256;
    if (buffer.size() > maxSamples) {
        buffer.erase(buffer.begin());
    }
    return true;
}

void SensorAPI::printINA219Sensors(const INA219ConvertedData& conv){
        ::printINA219Sensors(conv);         // Print INA219 readings (call global driver function)
}

void SensorAPI::printHX711Sensor(float reading)
{
    Serial.print("HX711 load: ");
    Serial.println(reading, 1);
}

void SensorAPI::printEncoderSensor(const EncoderConvertedData& reading)
{
    Serial.print("Filament: ");
    Serial.print(reading.distance_mm / 1000.0f, 3);
    Serial.print(" m (");
    Serial.print(reading.distance_mm, 1);
    Serial.print(" mm), speed: ");
    Serial.print(reading.speed_mm_s, 1);
    Serial.println(" mm/s");
}
