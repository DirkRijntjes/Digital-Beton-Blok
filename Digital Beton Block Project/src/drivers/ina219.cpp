#include "INA219.h"
#include "I2C_com_driver.h"
#include "config.h"
#include <math.h>
using namespace INA219Constants;

INA219CalibrationProfile calProfile;
// Initialize both INA219 sensors
bool initializeINA219Sensors(bool system_start)
{
  // Calculate calibration value based on expected max current
  float current_LSB = ProjectConfig::maximum_expected_current_A / 32768.0f; // A per bit; // in A
  calProfile.calValue = trunc(0.04096/(current_LSB * ProjectConfig::rshunt)); // aanpassen naderhand met echte calibratiewaarde getest gevonden
  calProfile.currentDivider_mA = 1.0f / (current_LSB * 1000.0f); // mA per bit
  calProfile.powerMultiplier_mW = (20.0f * current_LSB) * 1000.0f; // mW per bit

  // Initialize bus and probe devices via I2C logic driver
  bool sensor1_ok = I2C_Logic_Driver(system_start, ProjectConfig::INA219_ADDR_1);
  bool sensor2_ok = I2C_Logic_Driver(system_start, ProjectConfig::INA219_ADDR_2);

  if (sensor1_ok) {
    Serial.println("INA219-1 I2C communication established.");
  } 
  if (sensor2_ok) {
    Serial.println("INA219-2 I2C communication established.");
  }
  writeI2CRegister_MSB(ProjectConfig::INA219_ADDR_1, ProjectConfig::INA219_REG_CONFIG, 0x399F); // reset sensor 
  writeI2CRegister_MSB(ProjectConfig::INA219_ADDR_2, ProjectConfig::INA219_REG_CONFIG, 0x399F); // reset sensor

  return sensor1_ok && sensor2_ok;
}

bool configureINA219Sensors() 
{
  Serial.println("Configuring INA219 sensors...");
  // Apply the chosen calibration profile to any sensors that initialized;
  switch (ProjectConfig::INA219_CALIBRATION) 
  {
    case ProjectConfig::INA219Calibration::CAL_16V_400MA:
    {
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_1, ProjectConfig::INA219_REG_CALIBRATION, calProfile.calValue);
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_2, ProjectConfig::INA219_REG_CALIBRATION, calProfile.calValue);
      uint16_t config = ProjectConfig::INA219_CONFIG_BVOLTAGERANGE_16V |
                  ProjectConfig::INA219_CONFIG_GAIN_4_160MV | 
                  ProjectConfig::INA219_CONFIG_BADCRES_12BIT |
                  ProjectConfig::INA219_CONFIG_SADCRES_12BIT_1S_532US |
                  ProjectConfig::INA219_CONFIG_MODE_SANDBVOLT_CONTINUOUS;
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_1, ProjectConfig::INA219_REG_CONFIG, config);
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_2, ProjectConfig::INA219_REG_CONFIG, config);
      break;
    }
    case ProjectConfig::INA219Calibration::CAL_32V_2A:
    {
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_1, ProjectConfig::INA219_REG_CALIBRATION, calProfile.calValue);
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_2, ProjectConfig::INA219_REG_CALIBRATION, calProfile.calValue);
      uint16_t config = ProjectConfig::INA219_CONFIG_BVOLTAGERANGE_32V |
            ProjectConfig::INA219_CONFIG_GAIN_8_320MV | 
            ProjectConfig::INA219_CONFIG_BADCRES_12BIT |
            ProjectConfig::INA219_CONFIG_SADCRES_12BIT_1S_532US |
            ProjectConfig::INA219_CONFIG_MODE_SANDBVOLT_CONTINUOUS;
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_1, ProjectConfig::INA219_REG_CONFIG, config);
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_2, ProjectConfig::INA219_REG_CONFIG, config);
      break;
    }
    case ProjectConfig::INA219Calibration::CAL_32V_1A:
    {
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_1, ProjectConfig::INA219_REG_CALIBRATION, calProfile.calValue);
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_2, ProjectConfig::INA219_REG_CALIBRATION, calProfile.calValue);
      uint16_t config = ProjectConfig::INA219_CONFIG_BVOLTAGERANGE_32V |
            ProjectConfig::INA219_CONFIG_GAIN_8_320MV | 
            ProjectConfig::INA219_CONFIG_BADCRES_12BIT |
            ProjectConfig::INA219_CONFIG_SADCRES_12BIT_16S_8510US | // 8 samples averaged
            ProjectConfig::INA219_CONFIG_MODE_SANDBVOLT_CONTINUOUS;
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_1, ProjectConfig::INA219_REG_CONFIG, config);
      writeI2CRegister_MSB<uint16_t>(ProjectConfig::INA219_ADDR_2, ProjectConfig::INA219_REG_CONFIG, config);
      break;
    }
  }
  Serial.println("INA219 sensors configured successfully.");
  return true;
}

INA219Readings getINA219SensorReadings() 
{ 
  INA219Readings readings;
  //INA219Readings readings = {};
  // INA219_1 uitlezen
  readings.rawshuntvoltage[0] = readShuntVoltage_raw(ProjectConfig::INA219_ADDR_1);
  readings.rawbusvoltage[0]   = readBusVoltage_raw(ProjectConfig::INA219_ADDR_1);
  readings.rawcurrent_mA[0]   = readCurrent_raw(ProjectConfig::INA219_ADDR_1);
  readings.rawpower_mW[0]     = readPower_raw(ProjectConfig::INA219_ADDR_1);
  // INA219_2 uitlezen
  readings.rawshuntvoltage[1] = readShuntVoltage_raw(ProjectConfig::INA219_ADDR_2);
  readings.rawbusvoltage[1]   = readBusVoltage_raw(ProjectConfig::INA219_ADDR_2);
  readings.rawcurrent_mA[1]   = readCurrent_raw(ProjectConfig::INA219_ADDR_2);
  readings.rawpower_mW[1]     = readPower_raw(ProjectConfig::INA219_ADDR_2);
  return readings;
}

// Raw sensor reads 
uint16_t readBusVoltage_raw(uint8_t addr) 
{
  auto valueOpt = readI2CRegister_MSB<uint16_t>(addr, ProjectConfig::INA219_REG_BUSVOLTAGE, dummybytes);
  if (!valueOpt) {
    Serial.println("INA219: Failed to read bus voltage");
    return 0;
  }
  uint16_t value = *valueOpt;
    value >>= 3;
    return value * 4;  // Drop CNVR/OVF bits, convert to mV
}

int32_t readShuntVoltage_raw(uint8_t addr) 
{
    auto valueOpt = readI2CRegister_MSB<int16_t>(addr, ProjectConfig::INA219_REG_SHUNTVOLTAGE, dummybytes);
  if (!valueOpt) {
    Serial.println("INA219: Failed to read shunt voltage");
    return 0;
  }
  int16_t value = *valueOpt;
  return static_cast<int32_t>(value) * 10;  // 10 uV per bit -> mV
}

int16_t readCurrent_raw(uint8_t addr) {
  auto valueOpt = readI2CRegister_MSB<int16_t>(addr, ProjectConfig::INA219_REG_CURRENT, dummybytes);
  if (!valueOpt) {
    Serial.println("INA219: Failed to read current");
    return 0;
  }
  int16_t value = *valueOpt;
  return value;
}

uint16_t readPower_raw(uint8_t addr) {
  auto valueOpt = readI2CRegister_MSB<uint16_t>(addr, ProjectConfig::INA219_REG_POWER, dummybytes);
  if (!valueOpt) {
    Serial.println("INA219: Failed to read power");
    return 0;
  }
  uint16_t value = *valueOpt;
  return value;
}

void printINA219Sensors(const INA219ConvertedData& conv)
{
  // Print all the values separately
  Serial.print("Shunt Voltage: INA219-1 "); Serial.print(conv.shuntvoltage[0]); Serial.print(" mV") ; 
              Serial.print(" | INA219-2 "); Serial.print(conv.shuntvoltage[1]); Serial.println(" mV");
  Serial.print("Bus Voltage:   INA219-1 "); Serial.print(conv.busvoltage[0]); Serial.print(" V") ; 
              Serial.print(" | INA219-2 "); Serial.print(conv.busvoltage[1]);  Serial.println(" V");
  Serial.print("Load Voltage:  INA219-1 "); Serial.print(conv.loadvoltage[0]); Serial.print(" V") ; 
              Serial.print(" | INA219-2 "); Serial.print(conv.loadvoltage[1]); Serial.println(" V");
  Serial.print("Current:       INA219-1 "); Serial.print(conv.current_mA[0 ]); Serial.print(" mA") ; 
              Serial.print(" | INA219-2 "); Serial.print(conv.current_mA[1]); Serial.println(" mA");
  Serial.print("Power:         INA219-1 "); Serial.print(conv.power_mW[0]); Serial.print(" mW") ; 
              Serial.print(" | INA219-2 "); Serial.print(conv.power_mW[1]); Serial.println(" mW");
  
  // Print the total values of the sensors combined
  Serial.println("Total Sensor Readings:");
  Serial.print("Total Shunt Voltage: = ") ; Serial.print(conv.total_shunt_voltage); Serial.println(" mV");
  Serial.print("Total Bus Voltage: = "); Serial.print(conv.total_bus_voltage); Serial.println(" V");
  Serial.print("Total Load Voltage: = "); Serial.print(conv.total_load_voltage); Serial.println(" V");
  Serial.print("Total Current: = "); Serial.print(conv.total_current_mA); Serial.println(" mA");
  Serial.print("Total Power:   = "); Serial.print(conv.total_power_mW); Serial.println(" mW");
  Serial.println("");
}
