#include "sensor_api.h"
#include "config.h"

SensorAPI sensors;

void setup(void) 
{
    Serial.begin(115200);
    while (!Serial) { delay(1); }

    delay(5000); // Wait for Serial to stabilize

    Serial.println("Starting sensor initialization...");
    if (!sensors.begin()) {
        Serial.println("Some sensors failed to initialize!");
    }

    if (!sensors.configure()) {
        Serial.println("Some sensors failed to configure!");
    } else {
        Serial.println("All available sensors configured.");
    }
}

void loop(void)
{
    static unsigned long lastINARead = 0;
    static unsigned long lastHX711Read = 0;
    static unsigned long lastEncoderRead = 0;
    static unsigned long lastSensorPrint = 0;

    unsigned long now = millis();

     // --- INA219 ---
    if (now - lastINARead >= ProjectConfig::SAMPLE_RATE_mS_INA219 && sensors.status.ina219 == SensorStatusCode::OK) {
        lastINARead = now;
        sensors.ReadINA219Sensor(millis());  
    }

    if (now - lastHX711Read >= ProjectConfig::SAMPLE_RATE_mS_HX711 && sensors.status.hx711 == SensorStatusCode::OK) {
        lastHX711Read = now;
        sensors.ReadHX711Sensor(millis());
    }

    if (now - lastEncoderRead >= ProjectConfig::SAMPLE_RATE_mS_ENCODER &&
        sensors.status.encoder == SensorStatusCode::OK) {
        lastEncoderRead = now;
        sensors.ReadEncoderSensor(now);
    }
    
    if (now - lastSensorPrint >= 1000) { // Print every 1 seconds
        lastSensorPrint = now;
        sensors.printINA219Sensors(sensors.converted_data.ina219);
        if (sensors.status.hx711 == SensorStatusCode::OK) {
            sensors.printHX711Sensor(sensors.converted_data.hx711);
        }
        if (sensors.status.encoder == SensorStatusCode::OK) {
            sensors.printEncoderSensor(sensors.converted_data.encoder);
        }
    }
}
