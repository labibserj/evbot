#ifndef VL53L0X_WRAPPER_H
#define VL53L0X_WRAPPER_H
#include <stdint.h>
#include <stdbool.h>

/* Thin wrapper over ST's VL53L0X API, continuous-ranging mode.
 * Requires ST's VL53L0X core API source in the project (see README). */

bool VL53_Init(void);                                   /* true if sensor came up */
bool VL53_ReadDistance(uint16_t *out_mm, bool *out_valid); /* true if fresh sample read */

#endif /* VL53L0X_WRAPPER_H */
