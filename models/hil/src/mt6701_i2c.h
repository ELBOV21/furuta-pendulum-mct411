/* mt6701_i2c.h  MT6701 angle over I2C with a bounded wait, and a step timer. */
#ifndef MT6701_I2C_H
#define MT6701_I2C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Latest 14-bit angle (0..16383). The first call sets up I2C on sdaPin/sclPin.
 * Each read waits at most timeoutMs. On a failed read *ok is 0 and the last
 * good angle is returned. *readUs is the time the read took. */
int32_t mt6701Read(int32_t sdaPin, int32_t sclPin, int32_t clockHz, int32_t timeoutMs,
                   int32_t *ok, int32_t *readUs);

/* Microseconds since the previous call; 0 on the first call. */
int32_t stepGapUs(void);

#ifdef __cplusplus
}
#endif

#endif
