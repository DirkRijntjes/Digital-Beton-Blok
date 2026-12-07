#pragma once
#include <Arduino.h>

struct INA219Readings {
  
  int16_t rawshuntvoltage[2];
  uint16_t rawbusvoltage[2];
  uint16_t rawpower_mW[2];
  int16_t rawcurrent_mA[2];
};

struct INA219ConvertedData {
  float shuntvoltage[2];
  float busvoltage[2];
  float current_mA[2];
  float power_mW[2];
  float loadvoltage[2];
  
  float total_shunt_voltage = 0.0f;
  float total_bus_voltage = 0.0f;
  float total_load_voltage = 0.0f;
  float total_current_mA = 0.0f;
  float total_power_mW = 0.0f;
};

struct INA219CalibrationProfile {
    uint32_t calValue;
    float currentDivider_mA;
    float powerMultiplier_mW;
};

extern INA219CalibrationProfile calProfile;
INA219Readings getINA219SensorReadings();
void printINA219Sensors(const INA219ConvertedData& conv);
bool initializeINA219Sensors(bool system_start);
bool configureINA219Sensors();
int32_t readShuntVoltage_raw(uint8_t addr);
uint16_t readBusVoltage_raw(uint8_t addr);
int16_t readCurrent_raw(uint8_t addr);
uint16_t readPower_raw(uint8_t addr);

namespace INA219Constants 
{
  const uint8_t dummybytes = 0;
};
// Uses 16 bit registers so pass an uint16_t type as RegisterType

