#pragma once

#include <stdint.h>

void initializeFilamentCounter();
bool readFilamentEncoderCounts(int32_t& counts);
