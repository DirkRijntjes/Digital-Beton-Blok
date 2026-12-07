#include "sensor_api.h"

SensorAPI sensors;

void setup(void) 
{
    Serial.begin(115200);
    while (!Serial) { delay(1); }

    delay(5000); // Wait for Serial to stabilize

    Serial.println("Starting sensor initialization...");
    if (!sensors.begin()) {
        Serial.println("Some sensors failed to initialize!");
    } else {
        // Only configure if initialization succeeded
        if (!sensors.configure()) {
            Serial.println("Some sensors failed to configure!");
        } else Serial.println("All sensors configured.");
    }
}

void loop(void)
{
    static unsigned long lastINARead = 0;
    static unsigned long lastSensorPrint = 0;
    static unsigned long lastCalc_BATT = 0;
    static unsigned long lastCalc_SOC = 0;

    unsigned long now = millis();

     // --- INA219 ---
    if (now - lastINARead >= ProjectConfig::SAMPLE_RATE_mS_INA219 && sensors.status.ina219 == SensorStatusCode::OK) {
        lastINARead = now;
        sensors.ReadINA219Sensor(millis());  
    }

    if (now - lastCalc_SOC >= ProjectConfig::MATH_SOC_INTERVAL_MS && sensors.status.ina219 == SensorStatusCode::OK) {
        lastCalc_SOC = now;
        sensors.CalcSOC_Battery(); 
    }

    if (now - lastCalc_BATT >= ProjectConfig::MATH_BATTERY_OPERATING_TIME_INTERVAL_MS && sensors.status.ina219 == SensorStatusCode::OK) {
        lastCalc_BATT = now;
        sensors.CalcBatteryOperatingTime(); 
    }
    
    if (now - lastSensorPrint >= 1000) { // Print every 1 seconds
        lastSensorPrint = now;
        sensors.printMathFunctionResults();
        sensors.printINA219Sensors(sensors.converted_data.ina219);
    }
}
