#include <math.h>
#include "sensor_api.h"
#include "config.h"
#include "data_conversion.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

// Define shared state objects declared as extern in the header
StateOfChargeCalculation socCalc;
BatteryOperatingTimeCalculation battCalc;


INA219ConvertedData convertINA219Readings(const INA219Readings& readings) 
{
    INA219ConvertedData conv;
    for (int i = 0; i < 2; ++i) {
        conv.shuntvoltage[i] = static_cast<float>(readings.rawshuntvoltage[i]) * 0.01f; // 10 uV per bit -> mV
        conv.busvoltage[i] = static_cast<float>(readings.rawbusvoltage[i]) * 0.001f; // mV -> V

        conv.current_mA[i] = static_cast<float>(readings.rawcurrent_mA[i]) / calProfile.currentDivider_mA;

        conv.power_mW[i] = static_cast<float>(readings.rawpower_mW[i]) * calProfile.powerMultiplier_mW;
        conv.loadvoltage[i] = conv.busvoltage[i] - (conv.shuntvoltage[i] / 1000.0f);

        // battery charging current is not measured in the system
        conv.total_bus_voltage += conv.busvoltage[i];
        conv.total_shunt_voltage += conv.shuntvoltage[i];
        conv.total_load_voltage += conv.loadvoltage[i];
        conv.total_current_mA += conv.current_mA[i];
        conv.total_power_mW += abs(conv.power_mW[i]);
    }
    return conv;
}

// uitzoeken met 1 of 2 inas
StateOfChargeCalculation calculateStateOfChargePercent(const std::vector<std::pair<INA219ConvertedData, unsigned long>>& buffer)
{
    if (buffer.empty()) return socCalc;

    // Build list of valid (timestamp, current) pairs and sort by timestamp to ensure chronological order
    std::vector<std::pair<unsigned long, float>> samples;
    samples.reserve(buffer.size());
    for (const auto& conv : buffer) {
        if (conv.second == 0UL) continue; // skip uninitialized
        samples.emplace_back(conv.second, conv.first.total_current_mA);
    }

    if (samples.empty()) return socCalc;

    // sort by timestamp (ascending)
    std::sort(samples.begin(), samples.end(), [](const auto &a, const auto &b){ return a.first < b.first; });

    // Initialize on first call
    if (socCalc.first_timestamp_ms == 0UL) {
        socCalc.first_timestamp_ms = samples.front().first;
        socCalc.prev_timestamp_ms = samples.front().first;
        if (!socCalc.init_status) {
            socCalc.SOC_k_minus_1 = socCalc.SOC_start;
            socCalc.init_status = true;
        }
    }

    // If prev_timestamp_ms wasn't set, seed it
    if (socCalc.prev_timestamp_ms == 0UL) {
        socCalc.prev_timestamp_ms = samples.front().first;
    }

    // Process each sample chronologically
    for (const auto& sample : samples) {
        unsigned long timestamp_ms = sample.first;
        float current_mA = sample.second;

        // Calculate delta time from previous timestamp
        unsigned long delta_ms = timestamp_ms - socCalc.prev_timestamp_ms;

        // Ignore zero deltas or extremely large deltas (safety clamp, e.g., > 5s)
        if (delta_ms == 0 || delta_ms > 5000UL) {
            continue;
        }

        socCalc.delta_t_h = static_cast<double>(delta_ms) / 3600000.0; // convert ms to hours
        socCalc.I_k_mA = fabs(static_cast<double>(current_mA)); // use total current from INA219 readings. (must be pos for now)

        socCalc.SOC_k = (socCalc.SOC_k_minus_1 - (((1.0/ProjectConfig::C_RATED_MAH) * socCalc.I_k_mA * (socCalc.delta_t_h))/ ProjectConfig::COULOMB_EFF));
        socCalc.SOC_k = constrain(socCalc.SOC_k, 0.0, 1.0);
        socCalc.SOC_k_minus_1 = socCalc.SOC_k;

        // Update prev_timestamp_ms for the next iteration
        socCalc.prev_timestamp_ms = timestamp_ms;
    }

    socCalc.SOC_k_percent = socCalc.SOC_k * 100.0;
    return socCalc;
}

BatteryOperatingTimeCalculation calculateBatteryOperatingTime(const std::vector<std::pair<INA219ConvertedData, unsigned long>>& buffer)
{
    if (buffer.empty()) {return battCalc;}
    // Build list of valid (timestamp, current) pairs and sort by timestamp to ensure chronological order
    std::vector<std::pair<unsigned long, float>> samples;
    samples.reserve(buffer.size());
    for (const auto& conv : buffer) {
        if (conv.second == 0UL) continue; // skip uninitialized
        samples.emplace_back(conv.second, conv.first.total_current_mA);
    }

    if (samples.size() < 2) { // need at least two samples to compute delta time
        return battCalc;
    }

    // sort by timestamp (ascending)
    std::sort(samples.begin(), samples.end(), [](const auto &a, const auto &b){ return a.first < b.first; });

    // local accumulators (compute mAh properly)
    float total_mAh = 0.0f;
    float total_hours = 0.0f;

    for (size_t i = 1; i < samples.size(); ++i) {
        unsigned long dt_ms = samples[i].first - samples[i-1].first;
        if (dt_ms == 0 || dt_ms > 60000UL) continue; // skip zero or huge gaps
        float dt_h = static_cast<float>(dt_ms) / 3600000.0f;
        float cur_mA = fabsf(samples[i].second);
        // integrate current over dt to get mAh for this interval
        total_mAh += cur_mA * dt_h;
        total_hours += dt_h;
    }

    if (total_hours <= 0.0f) return battCalc;

    // Update battCalc with computed values
    battCalc.I_k_sum = total_mAh;      // stored as mAh
    battCalc.delta_t_h = total_hours;  // hours
    battCalc.I_estimated = battCalc.I_k_sum / battCalc.delta_t_h; // average mA
    if (battCalc.I_estimated <= 0.0f) {
        battCalc.t_empty = 0.0f;
    } else {
        battCalc.t_empty = ((socCalc.SOC_k * ProjectConfig::C_RATED_MAH) / battCalc.I_estimated);
    }

    // update timestamps for bookkeeping
    battCalc.first_timestamp_ms = samples.front().first;
    battCalc.prev_timestamp_ms = samples.back().first;

    return battCalc;
}

void printMathFunctionResults() {
    Serial.print("State of Charge (%): "); Serial.println(socCalc.SOC_k_percent, 2);

    unsigned long total_seconds = static_cast<unsigned long>(battCalc.t_empty * 3600.0f); // hours -> seconds
    int hours = total_seconds / 3600;
    int minutes = (total_seconds % 3600) / 60;

    Serial.print("Battery Operating Time: ");
    Serial.print(hours);
    Serial.print(" h ");
    Serial.print(minutes);
    Serial.println(" min");
}