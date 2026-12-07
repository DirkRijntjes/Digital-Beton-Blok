#pragma once
#include <cstdint>
#include <Wire.h>

// ============================================================
// ProjectConfig.h
// Central hardware and sensor configuration
// ============================================================

namespace ProjectConfig 
{   
    // I2C bus selection and speed
    constexpr uint32_t I2C_CLOCK_SPEED  = 400000; // 400 kHz
    inline TwoWire* I2CBus              = &Wire1;  // pointer to Wire1
    constexpr int I2C_BUS_SCL_PIN       = 16;
    constexpr int I2C_BUS_SDA_PIN       = 17;

    constexpr bool CALIBRATION_MODE_BMI323 = false; // Set to true to enter calibration mode for bmi323
    constexpr bool SELF_TEST_MODE_BMI323 = false; // Set to true to enter self-test mode for bmi323

    constexpr uint8_t BMI323_ADDR     = 0x69; // BMI323 address (7-bit)
    constexpr uint8_t BMM350_ADDR     = 0x14; // BMM350 address (7-bit)
    constexpr uint8_t INA219_ADDR_1   = 0x44; // INA219 addres (7-bit)
    constexpr uint8_t INA219_ADDR_2   = 0x45;  // INA219 addres (7-bit)
    constexpr uint8_t BMP581_ADDR     = 0x47; // BMP581 address (7-bit)

    // Testen met deze
    constexpr float SAMPLE_PERIOD_MS = 5.0f;   // 200 Hz
    constexpr float SAMPLE_PERIOD_S  = SAMPLE_PERIOD_MS / 1000.0f;  // 0.005 s
    constexpr float SAMPLE_RATE_HZ   = 1.0f / SAMPLE_PERIOD_S;      // 200 Hz

    // BMI323 and BMM350 sample rates need to match for proper orientation calculation
    constexpr unsigned long SAMPLE_RATE_ORIENTATION = 5UL; // 5 UL = 200 Hz sample rate
    constexpr auto SAMPLE_RATE_mS_BMI323 = SAMPLE_RATE_ORIENTATION; 
    constexpr auto SAMPLE_RATE_mS_BMM350 = SAMPLE_RATE_ORIENTATION;
    constexpr float OUTPUT_RATE_HZ = static_cast<float>(1000) / SAMPLE_RATE_ORIENTATION;  
    
    constexpr unsigned long SAMPLE_RATE_mS_INA219 = 100UL; // 10 Hz sample rate (100ms), real sample rate depends on averaging and conversion time. 
    constexpr unsigned long SAMPLE_RATE_mS_BMP581 = 200UL; // 5 Hz sample rate
 
    constexpr unsigned long MATH_ORI_VEL_INTERVAL_MS                = 20UL;  // 0.1 seconds interval for math function orientation, velocity
    constexpr unsigned long MATH_SOC_INTERVAL_MS                    = 800UL; // 0.4 seconds interval for math function state of charge
    constexpr unsigned long MATH_BATTERY_OPERATING_TIME_INTERVAL_MS = 800UL; // 0.8 seconds interval for math function battery operating time

    //-----------------------------------------------------------------------------------------------------------------------
    // Mathmetic constants

    // Gravity vector and constants for robot velocity calculation
    constexpr float gravity_vector[3]       = {0.0f, 0.0f, 9.80665f};                   // m/s²
    constexpr float gravity_constant        = 9.80665f;                                 // Standard gravity in m/s²
    constexpr double Q_vn[3]                = {0.2663e-3, 0.2806e-3, 0.0154e-3};        // velocity process noise
    constexpr double Q_bn[3]                = {0.0266e-3, 0.0281e-3, 0.0015e-3};        // bias process noise
    constexpr double P_vn[3]                = {0.1, 0.1, 0.1};                          // initial velocity uncertainty
    constexpr double P_bn[3]                = {1e-2, 1e-2, 1e-2};                       // initial bias uncertainty
    constexpr double R_zupt[3]              = {0.0155, 0.0012, 1.0982};                 // zero-velocity measurement noise
    constexpr float THRESHOLD_ZUPT          = 0.50f;                                    // m/s^2
    constexpr float VELOCITY_NEAR_ZERO      = 0.90f;                                    // m/s
    constexpr float DECEL_THRESH            = 1.20f;                                    // m/s^2
    constexpr float ACCEL_THRESH            = 1.20f;                                    // m/s^2


    //-----------------------------------------------------------------------------------------------------------------------
    // INA219 calibration selection
    enum class INA219Calibration : uint8_t {
        CAL_16V_400MA,
        CAL_32V_2A,
        CAL_32V_1A,
    };

    // Select desired INA219 calibration profile here
    constexpr INA219Calibration INA219_CALIBRATION = INA219Calibration::CAL_32V_1A;

    // INA219 calibration values and multipliers
    // zou 2 milli ohm moeten zijn?
    constexpr float rshunt = 0.1f; // Shunt resistor value in ohms
    constexpr float maximum_expected_current_A = 1.0f; // 1A
    constexpr float C_RATED_MAH = 400.0f; // Example value rated capacity in mAh
    constexpr float COULOMB_EFF = 0.95f; // Example value coulombic efficiency (0-1)

    //-----------------------------------------------------------------------------------------------------------------------
    // BMI323 Configuration
    enum class BMI323Calibration : uint8_t {
        CAL_NORMAL,             // 50Hz accelerometer and gyroscope
        CAL_HIGH_PERFORMANCE,   // 200Hz accelerometer and gyroscope
        CAL_TEST_PRESET         // for self-test, 100Hz accelerometer only
    };

    // Select desired BMI323 configuration profile here. Must match sample rate with BMM350!
    constexpr BMI323Calibration BMI323_Configuration = BMI323Calibration::CAL_HIGH_PERFORMANCE;
    constexpr uint16_t SOFT_RESET_CMD       = 0xDEAF;   // Soft reset

    //---------------------------------------------------------------------------------------------------------------
    // BMM350 Configuration
    enum class BMM350Configuration : uint8_t {
        CAL_NORMAL,         // 12.5Hz
        CAL_HIGH_ACCURACY,  // 1.56Hz
        CAL_HIGH_SPEED,     // 200Hz
        CAL_LOW_POWER       // 12.5Hz
    };

    // Select desired BMM350 configuration profile here
    constexpr BMM350Configuration BMM350_Configuration = BMM350Configuration::CAL_HIGH_SPEED;

    //---------------------------------------------------------------------------------------------------------------
    // BMP581 Configuration
    enum class BMP581Configuration : uint8_t {
        CAL_HIGH_SPEED, // low accuracy, fastest response
        CAL_NORMAL, // balanced
        CAL_HIGH_PRECISION, // very high accuracy, slowest response
    };

    constexpr BMP581Configuration BMP581_Configuration = BMP581Configuration::CAL_HIGH_PRECISION;

    // --------------------------------------------------------
    // INA219 Register Addresses
    constexpr uint8_t INA219_REG_CONFIG         = 0x00;
    constexpr uint8_t INA219_REG_SHUNTVOLTAGE   = 0x01;
    constexpr uint8_t INA219_REG_BUSVOLTAGE     = 0x02;
    constexpr uint8_t INA219_REG_POWER          = 0x03;
    constexpr uint8_t INA219_REG_CURRENT        = 0x04;
    constexpr uint8_t INA219_REG_CALIBRATION    = 0x05;

    //-----------------------------------------------------------------------------------------------------------------------
    // BMI323 Register Addresses
    constexpr uint8_t CHIP_ID_REG          = 0x00;
    constexpr uint8_t ERR_REG              = 0x01;
    constexpr uint8_t STATUS_REG           = 0x02;
    constexpr uint8_t ACC_CONF_REG         = 0x20;
    constexpr uint8_t GYR_CONF_REG         = 0x21;
    constexpr uint8_t ACC_DATA_X_REG       = 0x03;
    constexpr uint8_t ACC_DATA_Y_REG       = 0x04;
    constexpr uint8_t ACC_DATA_Z_REG       = 0x05;
    constexpr uint8_t GYR_DATA_X_REG       = 0x06;
    constexpr uint8_t GYR_DATA_Y_REG       = 0x07;
    constexpr uint8_t GYR_DATA_Z_REG       = 0x08;
    constexpr uint8_t TEMP_DATA_REG        = 0x09;
    constexpr uint8_t SENSOR_TIME_0_REG     = 0x0A;
    constexpr uint8_t SENSOR_TIME_1_REG     = 0x0B;
    constexpr uint8_t CMD_REG              = 0x7E;
    constexpr uint8_t FEATURE_IO0_REG      = 0x10;
    constexpr uint8_t FEATURE_IO1_REG      = 0x11;
    constexpr uint8_t FEATURE_IO2_REG      = 0x12;
    constexpr uint8_t FEATURE_IO_STATUS_REG = 0x14;
    constexpr uint8_t FEATURE_CTRL_REG     = 0x40;
    constexpr uint8_t ST_RESULT_REG       = 0x24;
    constexpr uint8_t GYR_SC_SELECT_REG   = 0x26;

    // Gyroscope self-calibration offset and gain registers
    constexpr uint8_t GYR_DP_OFF_X_REG = 0x66;
    constexpr uint8_t GYR_DP_GAIN_X_REG = 0x67;
    constexpr uint8_t GYR_DP_OFF_Y_REG = 0x68;
    constexpr uint8_t GYR_DP_GAIN_Y_REG = 0x69;
    constexpr uint8_t GYR_DP_OFF_Z_REG = 0x6A;
    constexpr uint8_t GYR_DP_GAIN_Z_REG = 0x6B;

    constexpr int eeAddress_gyr_offset_X = 0; // uses 0-1
    constexpr int eeAddress_gyr_offset_Y = 2; // uses 2-3
    constexpr int eeAddress_gyr_offset_Z = 4; // uses 4-5
    constexpr int eeAddress_gyr_gain_X   = 6; // uses 6-7
    constexpr int eeAddress_gyr_gain_Y   = 8; // uses 8-9
    constexpr int eeAddress_gyr_gain_Z   = 10; // uses 10-11
    // EEPROM addresses for storing calibration values
    constexpr int eeAddresses_calibration[6] = {
        eeAddress_gyr_offset_X, 
        eeAddress_gyr_offset_Y, 
        eeAddress_gyr_offset_Z, 
        eeAddress_gyr_gain_X,   
        eeAddress_gyr_gain_Y,   
        eeAddress_gyr_gain_Z
    };

  //---------------------------------------------------------------------------------------------------------------
  // INA219 Configuration Bit Masks 
  enum {
    INA219_CONFIG_BVOLTAGERANGE_16V     = (0x0000), // 0-16V Range
    INA219_CONFIG_BVOLTAGERANGE_32V     = (0x2000), // 0-32V Range
    INA219_CONFIG_GAIN_1_40MV           = (0x0000),  // Gain 1, 40mV Range
    INA219_CONFIG_GAIN_2_80MV           = (0x0800),  // Gain 2, 80mV Range
    INA219_CONFIG_GAIN_4_160MV          = (0x1000), // Gain 4, 160mV Range
    INA219_CONFIG_GAIN_8_320MV          = (0x1800), // Gain 8, 320mV Range

    INA219_CONFIG_BADCRES_9BIT          = (0x0000),  // 9-bit bus res = 0..511
    INA219_CONFIG_BADCRES_10BIT         = (0x0080), // 10-bit bus res = 0..1023
    INA219_CONFIG_BADCRES_11BIT         = (0x0100), // 11-bit bus res = 0..2047
    INA219_CONFIG_BADCRES_12BIT         = (0x0180), // 12-bit bus res = 0..4097
    INA219_CONFIG_BADCRES_12BIT_2S_1060US =
        (0x0480), // 2 x 12-bit bus samples averaged together
    INA219_CONFIG_BADCRES_12BIT_4S_2130US =
        (0x0500), // 4 x 12-bit bus samples averaged together
    INA219_CONFIG_BADCRES_12BIT_8S_4260US =
        (0x0580), // 8 x 12-bit bus samples averaged together
    INA219_CONFIG_BADCRES_12BIT_16S_8510US =
        (0x0600), // 16 x 12-bit bus samples averaged together
    INA219_CONFIG_BADCRES_12BIT_32S_17MS =
        (0x0680), // 32 x 12-bit bus samples averaged together
    INA219_CONFIG_BADCRES_12BIT_64S_34MS =
        (0x0700), // 64 x 12-bit bus samples averaged together
    INA219_CONFIG_BADCRES_12BIT_128S_69MS =
        (0x0780), // 128 x 12-bit bus samples averaged together

    INA219_CONFIG_SADCRES_9BIT_1S_84US      = (0x0000),   // 1 x 9-bit shunt sample
    INA219_CONFIG_SADCRES_10BIT_1S_148US    = (0x0008), // 1 x 10-bit shunt sample
    INA219_CONFIG_SADCRES_11BIT_1S_276US    = (0x0010), // 1 x 11-bit shunt sample
    INA219_CONFIG_SADCRES_12BIT_1S_532US    = (0x0018), // 1 x 12-bit shunt sample
    INA219_CONFIG_SADCRES_12BIT_2S_1060US =
        (0x0048), // 2 x 12-bit shunt samples averaged together
    INA219_CONFIG_SADCRES_12BIT_4S_2130US =
        (0x0050), // 4 x 12-bit shunt samples averaged together
    INA219_CONFIG_SADCRES_12BIT_8S_4260US =
        (0x0058), // 8 x 12-bit shunt samples averaged together
    INA219_CONFIG_SADCRES_12BIT_16S_8510US =
        (0x0060), // 16 x 12-bit shunt samples averaged together
    INA219_CONFIG_SADCRES_12BIT_32S_17MS =
        (0x0068), // 32 x 12-bit shunt samples averaged together
    INA219_CONFIG_SADCRES_12BIT_64S_34MS =
        (0x0070), // 64 x 12-bit shunt samples averaged together
    INA219_CONFIG_SADCRES_12BIT_128S_69MS =
        (0x0078), // 128 x 12-bit shunt samples averaged together
        INA219_CONFIG_MODE_SANDBVOLT_CONTINUOUS = 0x0007 // Shunt and bus, continuous
    };

    //---------------------------------------------------------------------------------------------------------------
    // BMI323 Configuration Bit Masks 
    enum {
        // ODR (Output Data Rate) settings bit offset 0, bit width 4
        ODR_SPEED_0_78125HZ = 0b0001,  // 0.78125 Hz output data rate
        ODR_SPEED_1_5625HZ  = 0b0010,  // 1.5625 Hz output data rate
        ODR_SPEED_3_125HZ   = 0b0011,  // 3.125 Hz output data rate
        ODR_SPEED_6_25HZ    = 0b0100,  // 6.25 Hz output data rate
        // The above are only supported in low power mode
        ODR_SPEED_12_5HZ    = 0b0101,  // 12.5 Hz output data rate
        ODR_SPEED_25HZ      = 0b0110,  // 25 Hz output data rate
        ODR_SPEED_50HZ      = 0b0111,  // 50 Hz output data rate
        ODR_SPEED_100_HZ    = 0b1000,  // 100 Hz output data rate
        ODR_SPEED_200HZ     = 0b1001,   // 200 Hz output data rate
        // The below are only supported in normal and high performance mode
        ODR_SPEED_400HZ     = 0b1010,   // 400 Hz output data rate
        ODR_SPEED_800HZ     = 0b1011,   // 800 Hz output data rate
        ODR_SPEED_1600HZ    = 0b1100,  // 1600 Hz output data rate
        ODR_SPEED_3200HZ    = 0b1101,  // 3200 Hz output data rate
        ODR_SPEED_6400HZ    = 0b1110,  // 6400 Hz output data rate

        // Accelerometer range settings bit offset 4, bit width 3
        ACC_RANGE_LSB_2G    = (0b000 << 4),   // ±2g 16,38 LSB/mg
        ACC_RANGE_LSB_4G    = (0b001 << 4),   // ±4g 8,19 LSB/mg
        ACC_RANGE_LSB_8G    = (0b010 << 4),   // ±8g 4,10 LSB/mg
        ACC_RANGE_LSB_16G   = (0b011 << 4),  // ±16g 2,05 LSB/mg

        // Gyroscope range settings bit offset 4, bit width 3
        GYR_RANGE_LSB_125DPS   = (0b000 << 4), // ±125 dps 262.144 LSB/dps
        GYR_RANGE_LSB_250DPS   = (0b001 << 4), // ±250 dps 131.072 LSB/dps
        GYR_RANGE_LSB_500DPS   = (0b010 << 4), // ±500 dps 65.536 LSB/dps
        GYR_RANGE_LSB_1000DPS  = (0b011 << 4), // ±1000 dps 32.768 LSB/dps
        GYR_RANGE_LSB_2000DPS  = (0b100 << 4), // ±2000 dps 16.400 LSB/dps

        // Filtering settings bit offset 7, bit width 1. for both accelerometer and gyroscope
        FILTERING_TO_ODR_2  = (0b0  << 7),  // Filter bandwidth to ODR/2
        FILTERING_TO_ODR_4  = (0b1  << 7),  // Filter bandwidth to ODR/4

        // Averaging settings bit offset 8, bit width 3 for accelerometer and gyroscope
        AVERAGING_1_SAMPLES     = (0b000 << 8), // No averaging, 1 sample
        AVERAGING_2_SAMPLES    = (0b001 << 8), // Average over 2 samples
        AVERAGING_4_SAMPLES    = (0b010 << 8), // Average over 4 samples
        AVERAGING_8_SAMPLES    = (0b011 << 8), // Average over 8 samples
        AVERAGING_16_SAMPLES   = (0b100 << 8), // Average over 16 samples
        AVERAGING_32_SAMPLES   = (0b101 << 8), // Average over 32 samples
        AVERAGING_64_SAMPLES   = (0b110 << 8), // Average over 64 samples

        // Accelerometer mode settings bit offset 12, bit width 3
        ACC_MODE_DISSABLE      = (0b000 << 12), // Accelerometer disabled
        ACC_MODE_EN_DUTYCYCLE  = (0b011 << 12), // Duty-cycled mode
        ACC_MODE_EN_CONT       = (0b100 << 12), // Continuous mode
        ACC_MODE_EN_HIGHPERF   = (0b111 << 12), // High performance mode

        // Gyroscope mode settings bit offset 12, bit width 3
        GYR_MODE_DISSABLE       = (0b000 << 12), // Gyroscope disabled
        GYR_MODE_DISSABLE_DRIVE = (0b001 << 12), // Gyroscope disabled with drive enabled
        GYR_MODE_EN_DUTYCYCLE   = (0b011 << 12), // Duty-cycled mode
        GYR_MODE_EN_CONT        = (0b100 << 12), // Continuous mode
        GYR_MODE_EN_HIGHPERF    = (0b111 << 12), // High performance mode

        //---------------------------------------------------------------------------------------------
        // BMI323 Self-Calibration and Self-Test Options
        GYR_SELF_CALB_EN_SENS       = (0x01 << 0),  // Enable gyroscope self-calibration for sensitivity
        GYR_SELF_CALB_EN_OFFSET     = (0x01 << 1),  // Enable gyroscope self-calibration for offset
        GYR_APPLY_CORRECTION        = (0x01 << 2),  // Apply gyroscope self-calibration correction
        CMD_SELF_CALIBRATION        = 0x0101,       // Command to start self-calibration
        CMD_SELF_TEST               = 0x0100,       // Command to start self-test
        GYR_DP_OFF_BITWIDTH         = 10,           // Gyroscope offset bit width
        GYR_DP_GAIN_BITWIDTH        = 7             // Gyroscope gain bit width
    };
} // namespace ProjectConfig

namespace BMP581Registers 
{
    constexpr uint8_t CMD_REG = 0x00; // Command register address
    constexpr uint8_t CHIP_ID_REG = 0x01; // Chip ID register address
    constexpr uint8_t STATUS_REG = 0x28; // Status register address
    constexpr uint8_t DSP_IIR_CONFIG_REG = 0x31; // DSP IIR configuration register address
    constexpr uint8_t ODR_CONFIG_REG = 0x37; // ODR configuration register address
    constexpr uint8_t OSR_CONFIG_REG = 0x36; // OSR configuration register address
    constexpr uint8_t TEMP_XLSB_REG = 0x1D; // Temperature XLSB register address
    constexpr uint8_t TEMP_LSB_REG = 0x1E; // Temperature LSB register address
    constexpr uint8_t TEMP_MSB_REG = 0x1F; // Temperature MSB register address

    constexpr uint8_t ODR_NORMAL = 0b01; // Normal mode
    constexpr uint8_t ODR_STANDBY = 0b00; // Standby mode
    constexpr uint8_t ODR_FORCED = 0b10; // Forced mode
} // namespace BMP581Registers