#include <Wire.h>
#include "I2C_com_driver.h"
#include "config.h"
#include <Arduino.h>

void I2CBusRecovery()
{
    pinMode(ProjectConfig::I2C_BUS_SCL_PIN, INPUT);
    pinMode(ProjectConfig::I2C_BUS_SDA_PIN, INPUT);
    if (digitalRead(ProjectConfig::I2C_BUS_SDA_PIN) == LOW) 
    {
        Serial.println("I2C bus stuck, attempting recovery...");
        pinMode(ProjectConfig::I2C_BUS_SDA_PIN, OUTPUT);
        pinMode(ProjectConfig::I2C_BUS_SCL_PIN, OUTPUT);
        for (int i = 0; i < 9; i++)
        {
            digitalWrite(ProjectConfig::I2C_BUS_SCL_PIN, HIGH);
            delayMicroseconds(10); // Short delay to allow the line to stabilize
            digitalWrite(ProjectConfig::I2C_BUS_SCL_PIN, LOW);
            delayMicroseconds(10); // Short delay to allow the line to stabilize  
        }
        // Generate a STOP condition, slower than required for safety
        digitalWrite(ProjectConfig::I2C_BUS_SCL_PIN, HIGH);
        delayMicroseconds(5); // Short delay to allow the line to stabilize
        digitalWrite(ProjectConfig::I2C_BUS_SDA_PIN, LOW);
        delayMicroseconds(5); // Short delay to allow the line to stabilize
        digitalWrite(ProjectConfig::I2C_BUS_SDA_PIN, LOW);
        delayMicroseconds(5); // Short delay to allow the line to stabilize
    }
    if (digitalRead(ProjectConfig::I2C_BUS_SDA_PIN) == LOW) 
    {
        Serial.println("I2C bus recovery failed, SDA line still low.");
    }
}

// Initialize the I2C bus with specified clock speed
void I2CBusInitialize() 
{
    // Ensure bus is not stuck before initializing
    I2CBusRecovery();
    ProjectConfig::I2CBus->begin();
    ProjectConfig::I2CBus->setClock(ProjectConfig::I2C_CLOCK_SPEED);
}

// Check if the specified I2C device is present on the bus
int checkI2CDevicePresent(uint8_t address) 
{
    uint8_t addr7 = address & 0x7F;
    ProjectConfig::I2CBus->beginTransmission(addr7);
    int I2C_device_response = ProjectConfig::I2CBus->endTransmission();
    Serial.print("I2C response for 0x"); Serial.print(addr7, HEX); Serial.print(": ");
    Serial.println(I2C_device_response);
    return I2C_device_response;
}

bool i2cScanWire1(uint8_t address) 
{ 
    uint8_t addr7 = address & 0x7F;
    Serial.print("Starting I2C scan for 0x"); Serial.println(addr7, HEX);
    Serial.println("Scanning...");
    int I2C_device_response = checkI2CDevicePresent(addr7);

    if (I2C_device_response == 0) {
        Serial.print("I2C device found at address 0x"); Serial.println(addr7, HEX);
        return true;
    }
    Serial.print("No I2C device found at address 0x"); Serial.println(addr7, HEX);
    switch (I2C_device_response) {
      case 1: Serial.println("Data too long to fit in transmit buffer"); break;
      case 2: Serial.println("Received NACK on transmit of address"); break;
      case 3: Serial.println("Received NACK on transmit of data"); break;
      case 4: Serial.println("Other error"); break;
      case 5: Serial.println("Timeout error"); break;
      default: Serial.println("Unknown error"); break;
    }
    return false;
}

bool I2C_Logic_Driver(bool system_start, uint8_t address)
{
    uint8_t addr7 = address & 0x7F;
    // System start since power off: initialize bus if requested
    if (system_start) {
        I2CBusInitialize();
    }

    // Probe the address once
    if (!i2cScanWire1(addr7)) {
        Serial.print("Probe failed for 0x"); Serial.println(addr7, HEX);
        return false;
    }
    return true; // unknown device
}

