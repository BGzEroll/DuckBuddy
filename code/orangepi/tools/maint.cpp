#include "../io/direct.h"
// No raw UART or servo write API.
extern "C" {
static direct::serial_bus bus;
int connect_pdb() { return bus.open_port(); }
int inventory(const uint8_t *ids, uint8_t *out) {
  return bus.inventory(ids, out);
}
int invoke(unsigned op, void *out, unsigned n, const void *in, unsigned size) {
  return bus.call(op, out, n, in, size);
}
int blocked() { return bus.blocked; }
}
