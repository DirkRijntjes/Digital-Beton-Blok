#pragma once
#include <math.h>
#include <vector>
#include <utility>
#include "config.h"
#include "INA219.h"

struct StateOfChargeCalculation
{
    double SOC_k                         = 0.0; // Current state of charge (fraction)
    double SOC_start                     = 1.0; // Starting state of charge (fraction)
    double SOC_k_minus_1                 = 1.0; // start at 100%
    double I_k_mA                        = 0.0; // Current at time k in mA
    double SOC_k_percent                 = 0.0; // State of charge in percent
    double delta_t_h                     = 0.0; // Time difference in hours
    unsigned long first_timestamp_ms    = 0UL;    // First timestamp in milliseconds
    unsigned long prev_timestamp_ms     = 0UL;    // Previous timestamp in milliseconds

    bool init_status                     = false;
};

struct BatteryOperatingTimeCalculation
{
    unsigned long first_timestamp_ms    = 0UL;  // First timestamp in milliseconds
    float t_empty                       = 0.0f; // Estimated time to empty in hours
    float I_estimated                   = 0.0f; // Estimated average current in mA
    float I_k_sum                       = 0.0f; // Accumulated current in mAh
    float delta_t_h                     = 0.0f; // Time difference in seconds
    unsigned long prev_timestamp_ms     = 0UL;  // Previous timestamp in milliseconds
};

extern StateOfChargeCalculation socCalc;
extern BatteryOperatingTimeCalculation battCalc;

INA219ConvertedData convertINA219Readings(const INA219Readings& readings);
StateOfChargeCalculation calculateStateOfChargePercent(const std::vector<std::pair<INA219ConvertedData, unsigned long>>& buffer);
BatteryOperatingTimeCalculation calculateBatteryOperatingTime(const std::vector<std::pair<INA219ConvertedData, unsigned long>>& buffer);

void printMathFunctionResults();

