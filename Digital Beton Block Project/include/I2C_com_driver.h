// I2C driver public header (moved to include/)
#pragma once
#include <Wire.h>
#include <optional>
#include <type_traits>
#include "config.h"

// Function prototypes implemented in src/drivers/i2c_com_driver.cpp
void I2CBusRecovery();
void I2CBusInitialize();
int checkI2CDevicePresent(uint8_t address);
bool I2C_Logic_Driver(bool system_start, uint8_t device_select);

template <typename RegisterType>
void writeI2CRegister_MSB(uint8_t deviceAddress, uint8_t registerAddress, RegisterType value)
{
    using WideType = std::make_unsigned_t<RegisterType>; // always unsigned version
    WideType temp = static_cast<WideType>(value);

    ProjectConfig::I2CBus->beginTransmission(deviceAddress);
    ProjectConfig::I2CBus->write(registerAddress);
    for (int8_t i = sizeof(RegisterType) - 1; i >= 0; i--) {
        uint8_t byte = static_cast<uint8_t>((temp >> (8 * i)) & 0xFF);
        ProjectConfig::I2CBus->write(byte); // MSB first
    }
    ProjectConfig::I2CBus->endTransmission();
}

template <typename RegisterType> 
std::optional<RegisterType> readI2CRegister_MSB(uint8_t deviceAddress, uint8_t registerAddress, uint8_t dummyBytes = 0)
{
    constexpr uint8_t byteCount = sizeof(RegisterType);

    ProjectConfig::I2CBus->beginTransmission(deviceAddress);
    ProjectConfig::I2CBus->write(registerAddress);
    if (ProjectConfig::I2CBus->endTransmission(false) != 0) 
        return std::nullopt;

    uint8_t totalBytes = dummyBytes + byteCount;
    if (ProjectConfig::I2CBus->requestFrom(deviceAddress, totalBytes) < totalBytes) 
        return std::nullopt;

    // Discard dummy bytes
    for (uint8_t i = 0; i < dummyBytes; i++) 
        ProjectConfig::I2CBus->read();
    
    using WideType = std::make_unsigned_t<RegisterType>;  // e.g. int16_t -> uint16_t
    WideType result = 0;

    for (uint8_t i = 0; i < byteCount; i++) {
        if (ProjectConfig::I2CBus->available()) {
            uint8_t b = ProjectConfig::I2CBus->read();
            result = (result << 8) | static_cast<WideType>(b); // MSB first
        } else {
            return std::nullopt;
        }
    }
    return static_cast<RegisterType>(result);
}
