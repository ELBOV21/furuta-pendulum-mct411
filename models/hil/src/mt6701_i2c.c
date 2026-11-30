/* mt6701_i2c.c  MT6701 angle over I2C with a bounded wait, and a step timer.
 *
 * The Simulink I2C Read block goes through the Arduino Wire library, where a
 * failed read stalled for about 1 s in the bench test. The model step and the
 * External mode work run in one task, so a stall stops the control loop. This
 * file calls the ESP-IDF I2C driver directly: every read has a time limit and
 * reports whether it worked and how long it took. Written for the legacy I2C
 * driver of ESP32 Arduino core 2.x (ESP-IDF 4.4). Call it from a task, not
 * from an interrupt: it blocks while the transfer runs. */
#include "mt6701_i2c.h"
#include "freertos/FreeRTOS.h"
#include "driver/i2c.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

#define I2C_PORT I2C_NUM_0
#define MT6701_ADDRESS 0x06      /* default 7-bit address */
#define ANGLE_REGISTER 0x03      /* angle<13:6>, then 0x04 holds angle<5:0> in bits 7:2 */

/* Retries (FP-74). On 2026-11-30 the missed reads came at one PWM pulse width, as
 * if the motor's switching edge hit the same bit of the transfer: the 5 ms step is
 * exactly 100 periods of the 20 kHz PWM. The wait before a retry varies so that it
 * starts at another moment of the PWM period. No retry after RETRY_BUDGET_US: the
 * step has 5 ms, and one read can wait timeoutMs (2 ms). */
#define MAX_RETRIES 2
#define RETRY_BUDGET_US 1000

static uint8_t ready;
static uint32_t wait;
static int32_t lastAngle;
static int64_t lastStep;

static esp_err_t setupBus(int sdaPin, int sclPin, uint32_t clockHz)
{
    i2c_config_t config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = sdaPin,
        .scl_io_num = sclPin,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = clockHz,
    };
    esp_err_t result = i2c_param_config(I2C_PORT, &config);
    if (result == ESP_OK) {
        result = i2c_driver_install(I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);
    }
    return result;
}

int32_t mt6701Read(int32_t sdaPin, int32_t sclPin, int32_t clockHz, int32_t timeoutMs,
                   int32_t *ok, int32_t *readUs, int32_t *retries)
{
    const uint8_t angleRegister = ANGLE_REGISTER;
    uint8_t data[2] = {0, 0};
    int64_t start = esp_timer_get_time();
    esp_err_t result = ESP_OK;
    int32_t tries = 0;

    if (!ready) {
        result = setupBus((int)sdaPin, (int)sclPin, (uint32_t)clockHz);
        ready = (result == ESP_OK);
    }
    if (result == ESP_OK) {
        result = i2c_master_write_read_device(I2C_PORT, MT6701_ADDRESS, &angleRegister, 1,
                                              data, 2, timeoutMs / portTICK_PERIOD_MS);
        while (result != ESP_OK && tries < MAX_RETRIES && esp_timer_get_time() - start < RETRY_BUDGET_US) {
            wait = (wait + 17) % 47;             /* 5 to 51 us, another moment of the 50 us period */
            esp_rom_delay_us(5 + wait);
            tries++;
            result = i2c_master_write_read_device(I2C_PORT, MT6701_ADDRESS, &angleRegister, 1,
                                                  data, 2, timeoutMs / portTICK_PERIOD_MS);
        }
    }
    if (result == ESP_OK) {
        lastAngle = ((int32_t)data[0] << 6) | (data[1] >> 2);
    }
    *ok = (result == ESP_OK);
    *retries = tries;
    *readUs = (int32_t)(esp_timer_get_time() - start);
    return lastAngle;
}

int32_t stepGapUs(void)
{
    int64_t now = esp_timer_get_time();
    int32_t gap = lastStep ? (int32_t)(now - lastStep) : 0;
    lastStep = now;
    return gap;
}
