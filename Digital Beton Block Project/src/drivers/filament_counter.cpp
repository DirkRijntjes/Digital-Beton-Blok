#include <Arduino.h>
#include "config.h"
#include "filament_counter.h"

namespace
{
volatile int32_t encoderCounts = 0;
volatile uint8_t previousEncoderState = 0;
bool encoderInitialized = false;

// Index is (previous state << 2) | current state.
constexpr int8_t QUADRATURE_TRANSITIONS[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

uint8_t readEncoderState()
{
    return static_cast<uint8_t>(
        (digitalRead(ProjectConfig::ENCODER_PIN_1) << 1) |
         digitalRead(ProjectConfig::ENCODER_PIN_2));
}

void encoderISR()
{
    const uint8_t currentState = readEncoderState();
    const uint8_t transition =
        static_cast<uint8_t>((previousEncoderState << 2) | currentState);

    encoderCounts += QUADRATURE_TRANSITIONS[transition] *
                     ProjectConfig::ENCODER_DIRECTION;
    previousEncoderState = currentState;
}
}

void initializeFilamentCounter()
{
    pinMode(ProjectConfig::ENCODER_PIN_1, INPUT_PULLUP);
    pinMode(ProjectConfig::ENCODER_PIN_2, INPUT_PULLUP);

    noInterrupts();
    encoderCounts = 0;
    previousEncoderState = readEncoderState();
    interrupts();

    attachInterrupt(digitalPinToInterrupt(ProjectConfig::ENCODER_PIN_1),
                    encoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ProjectConfig::ENCODER_PIN_2),
                    encoderISR, CHANGE);
    encoderInitialized = true;
}

bool readFilamentEncoderCounts(int32_t& counts)
{
    if (!encoderInitialized) {
        return false;
    }

    noInterrupts();
    counts = encoderCounts;
    interrupts();
    return true;
}