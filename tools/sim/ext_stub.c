#include <stdint.h>
static uint32_t sim_ext_ps;
uint32_t dt_ext_get(void) { return sim_ext_ps; }
void dt_ext_set(uint32_t ps) { sim_ext_ps = ps; }
