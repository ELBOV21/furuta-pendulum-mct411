/* pcnt_encoder.h  Quadrature encoder read through the ESP32 pulse-counter (PCNT) hardware. */
#ifndef PCNT_ENCODER_H
#define PCNT_ENCODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Position in quadrature counts (4 per encoder pulse), 32-bit.
 * The first call configures PCNT unit `unit` (0..7) on pins pinA/pinB and
 * starts it at 0. Pulses shorter than glitchNs (0..12787 ns) are ignored. */
int32_t pcntEncoderRead(int32_t unit, int32_t pinA, int32_t pinB, int32_t glitchNs);

#ifdef __cplusplus
}
#endif

#endif
