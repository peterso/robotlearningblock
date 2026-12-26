// Stand-in for the PC: uniform 32-bit numbers with a fixed seed.
#pragma once
#include <cstdint>
#include <random>
inline uint32_t esp_random() { static std::mt19937 generator(1); return generator(); }
