/* rig_link.c  Byte link to the PC over UART0 (the USB serial port), FP-80.
 *
 * The ESP-IDF UART driver with ring buffers: a write copies the frame into the
 * transmit buffer and the hardware sends it in the background, so the 5 ms
 * control step never waits for the wire. A frame that does not fit is dropped
 * whole (the PC sees a gap in the sequence numbers), never sent in part.
 * If something else installed a driver on UART0 first, it is replaced. */
#include "rig_link.h"
#include "driver/uart.h"

#define RIG_UART UART_NUM_0
#define RIG_TX_BUFFER 4096   /* 70 telemetry frames: 350 ms of slack */
#define RIG_RX_BUFFER 1024

static int opened = 0;

static void rigLinkOpen(int32_t baud)
{
    uart_config_t config = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };
    if (uart_is_driver_installed(RIG_UART)) {
        uart_driver_delete(RIG_UART);
    }
    uart_driver_install(RIG_UART, RIG_RX_BUFFER, RIG_TX_BUFFER, 0, NULL, 0);
    uart_param_config(RIG_UART, &config);
    uart_set_pin(RIG_UART, 1, 3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);   /* TX0, RX0 */
    opened = 1;
}

int32_t rigLinkWrite(const uint8_t *data, int32_t n, int32_t baud)
{
    size_t room = 0;
    if (!opened) {
        rigLinkOpen(baud);
    }
    if (n <= 0 || uart_get_tx_buffer_free_size(RIG_UART, &room) != ESP_OK || room < (size_t)n) {
        return 0;
    }
    return (int32_t)uart_write_bytes(RIG_UART, (const char *)data, (size_t)n);
}

int32_t rigLinkRead(uint8_t *data, int32_t capacity, int32_t baud)
{
    size_t available = 0;
    int read;
    if (!opened) {
        rigLinkOpen(baud);
    }
    if (capacity <= 0 || uart_get_buffered_data_len(RIG_UART, &available) != ESP_OK || available == 0) {
        return 0;
    }
    if (available > (size_t)capacity) {
        available = (size_t)capacity;
    }
    read = uart_read_bytes(RIG_UART, data, (uint32_t)available, 0);
    return read < 0 ? 0 : (int32_t)read;
}
