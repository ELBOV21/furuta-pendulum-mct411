/* rig_link.h  Byte link to the PC over the board's USB serial port (UART0), for the
 * telemetry and command frames of the rig console (FP-80). Replaces External mode. */
#ifndef RIG_LINK_H
#define RIG_LINK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Sends n bytes if the transmit buffer has room for all of them, without waiting.
 * Returns n, or 0 if the frame was dropped (buffer full). The first call of
 * rigLinkWrite or rigLinkRead opens UART0 at `baud`. */
int32_t rigLinkWrite(const uint8_t *data, int32_t n, int32_t baud);

/* Copies up to `capacity` received bytes into `data`, without waiting. Returns the count. */
int32_t rigLinkRead(uint8_t *data, int32_t capacity, int32_t baud);

#ifdef __cplusplus
}
#endif

#endif
