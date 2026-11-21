/* pcnt_encoder.c  Quadrature encoder read through the ESP32 pulse-counter (PCNT) hardware.
 *
 * Every edge of A and B is counted by the PCNT unit itself, not by an
 * interrupt, so no edge is lost when the CPU is busy, and the input filter
 * drops noise spikes shorter than glitchNs. Written for the legacy PCNT
 * driver of ESP32 Arduino core 2.x (ESP-IDF 4.4).
 *
 * The hardware counter is 16-bit and returns to 0 when it reaches
 * +-PCNT_LIMIT. Each read adds the change since the previous read, taken
 * modulo PCNT_LIMIT, to a 32-bit position. That is exact as long as the
 * shaft moves less than PCNT_LIMIT/2 counts between two reads (15000 counts
 * in one sample; the motor encoder gives under 100 per 10 ms). */
#include "pcnt_encoder.h"
#include "driver/pcnt.h"

#define PCNT_LIMIT 30000
#define APB_CYCLES_PER_US 80
#define FILTER_MAX_CYCLES 1023

static int32_t position[PCNT_UNIT_MAX];
static int16_t lastRaw[PCNT_UNIT_MAX];
static uint8_t ready[PCNT_UNIT_MAX];

static void setupUnit(pcnt_unit_t unit, int pinA, int pinB, int32_t glitchNs)
{
    /* Channel 0 counts edges of A, direction from the level of B.
     * Channel 1 counts edges of B, direction from the level of A.
     * Together: all 4 edges per pulse, signed by the rotation direction. */
    pcnt_config_t config = {
        .pulse_gpio_num = pinA,
        .ctrl_gpio_num = pinB,
        .lctrl_mode = PCNT_MODE_REVERSE,
        .hctrl_mode = PCNT_MODE_KEEP,
        .pos_mode = PCNT_COUNT_DEC,
        .neg_mode = PCNT_COUNT_INC,
        .counter_h_lim = PCNT_LIMIT,
        .counter_l_lim = -PCNT_LIMIT,
        .unit = unit,
        .channel = PCNT_CHANNEL_0,
    };
    pcnt_unit_config(&config);
    config.pulse_gpio_num = pinB;
    config.ctrl_gpio_num = pinA;
    config.pos_mode = PCNT_COUNT_INC;
    config.neg_mode = PCNT_COUNT_DEC;
    config.channel = PCNT_CHANNEL_1;
    pcnt_unit_config(&config);

    int32_t cycles = glitchNs * APB_CYCLES_PER_US / 1000;
    if (cycles > FILTER_MAX_CYCLES) {
        cycles = FILTER_MAX_CYCLES;
    }
    if (cycles > 0) {
        pcnt_set_filter_value(unit, (uint16_t)cycles);
        pcnt_filter_enable(unit);
    } else {
        pcnt_filter_disable(unit);
    }

    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
}

int32_t pcntEncoderRead(int32_t unit, int32_t pinA, int32_t pinB, int32_t glitchNs)
{
    int16_t raw = 0;
    int32_t change;

    if (unit < 0 || unit >= PCNT_UNIT_MAX) {
        return 0;
    }
    if (!ready[unit]) {
        setupUnit((pcnt_unit_t)unit, (int)pinA, (int)pinB, glitchNs);
        position[unit] = 0;
        lastRaw[unit] = 0;
        ready[unit] = 1;
    }

    pcnt_get_counter_value((pcnt_unit_t)unit, &raw);
    change = (int32_t)raw - lastRaw[unit];
    if (change > PCNT_LIMIT / 2) {
        change -= PCNT_LIMIT;
    } else if (change < -PCNT_LIMIT / 2) {
        change += PCNT_LIMIT;
    }
    lastRaw[unit] = raw;
    position[unit] += change;
    return position[unit];
}
