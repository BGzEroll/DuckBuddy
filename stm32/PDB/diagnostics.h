#pragma once
#include <stdint.h>

namespace diagnostics {
void update();
void cycle(uint8_t *wire, unsigned size, uint16_t seq, const uint8_t *ids, unsigned count);
} // namespace diagnostics
