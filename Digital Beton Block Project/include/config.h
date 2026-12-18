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

    constexpr uint8_t INA219_ADDR_1   = 0x44; // INA219 addres (7-bit)
    constexpr uint8_t INA219_ADDR_2   = 0x45;  // INA219 addres (7-bit)

    // Testen met deze
    constexpr float SAMPLE_PERIOD_MS = 5.0f;   // 200 Hz
    constexpr float SAMPLE_PERIOD_S  = SAMPLE_PERIOD_MS / 1000.0f;  // 0.005 s
    constexpr float SAMPLE_RATE_HZ   = 1.0f / SAMPLE_PERIOD_S;      // 200 Hz
    
    constexpr unsigned long SAMPLE_RATE_mS_INA219 = 100UL; // 10 Hz sample rate (100ms), real sample rate depends on averaging and conversion time. 
 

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
    // --------------------------------------------------------
    // INA219 Register Addresses
    constexpr uint8_t INA219_REG_CONFIG         = 0x00;
    constexpr uint8_t INA219_REG_SHUNTVOLTAGE   = 0x01;
    constexpr uint8_t INA219_REG_BUSVOLTAGE     = 0x02;
    constexpr uint8_t INA219_REG_POWER          = 0x03;
    constexpr uint8_t INA219_REG_CURRENT        = 0x04;
    constexpr uint8_t INA219_REG_CALIBRATION    = 0x05;

    //-----------------------------------------------------------------------------------------------------------------------
    // HX711 load cell configuration
    // HX711 load cell pins (may change not certain yet)
    constexpr int loadcell_dout_pin = 2; // HX711 DOUT pin
    constexpr int loadcell_sck_pin = 3;  // HX711 SCK pin
    constexpr unsigned long SAMPLE_RATE_mS_HX711 = 100UL;
    constexpr unsigned long HX711_READY_TIMEOUT_MS = 1000UL;
    constexpr uint8_t HX711_TARE_SAMPLES = 10;
    constexpr float HX711_SCALE_FACTOR = 2280.0f; // Calibrate for this load cell and desired units

    //---------------------------------------------------------------------------------------------------------------
    // Optical quadrature encoder (Teensy 4.0 pins; keep clear of Wire1 on pins 16/17)
    constexpr int ENCODER_PIN_1 = 6;
    constexpr int ENCODER_PIN_2 = 7;
    constexpr int ENCODER_DIRECTION = 1; // Use -1 to reverse reported direction
    constexpr unsigned long SAMPLE_RATE_mS_ENCODER = 100UL;
    constexpr float PULLEY_CIRCUMFERENCE_MM = 139.8f;
    // Effective quadrature counts per pulley revolution; verify against the encoder datasheet.
    constexpr int32_t ENCODER_COUNTS_PER_REV = 720;
    const int minStoppedSession = 5;                                    // in sec
    const int minMovementDetected = 15;                                 // in sec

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

} // namespace ProjectConfig