#pragma once
#include <cstdint>
void recordRegisterWrite(unsigned reg, uint32_t bits);
#define REG_WRITE(reg, bits) recordRegisterWrite(reg, bits)
