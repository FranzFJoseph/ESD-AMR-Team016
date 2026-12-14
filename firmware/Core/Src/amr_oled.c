#include "amr_oled.h"

#include <string.h>

#define OLED_COL_OFFSET 2u
#define OLED_STABLE_SAMPLES 20u
#define OLED_RETRY_US 500000u
#define OLED_BUDGET_US 2600u
#define IMU_RESERVE_US 1000u

/* Configure page addressing for the existing SSD1306/SH1106 display. Keep
 * command parameters in the same transfer as their command. */
static const uint8_t init[][3] = {
    {2u, 0xAE}, {3u, 0xD5, 0x80}, {3u, 0xA8, 0x3F}, {3u, 0xD3, 0x00},
    {2u, 0x40}, {3u, 0x8D, 0x14}, {3u, 0x20, 0x02}, {2u, 0xA1},
    {2u, 0xC8}, {3u, 0xDA, 0x12}, {3u, 0x81, 0xCF}, {3u, 0xD9, 0xF1},
    {3u, 0xDB, 0x40}, {2u, 0xA4}, {2u, 0xA6}, {2u, 0x2E}, {2u, 0xAF}
};

static AmrI2cResult flush_changed_chunk(AmrOled *oled, uint32_t deadline, AmrOledWrite write)
{
    for (unsigned step = 0; step < AMR_OLED_CHUNKS; ++step) {
        const unsigned chunk = (oled->cursor + step) % AMR_OLED_CHUNKS;
        const unsigned offset = chunk * AMR_OLED_CHUNK;
        const uint8_t mask = (uint8_t)(1u << (chunk % 8u));
        if ((oled->valid[chunk / 8u] & mask) &&
            memcmp(oled->pixels + offset, oled->sent + offset, AMR_OLED_CHUNK) == 0)
            continue;

        const uint8_t column = (uint8_t)(offset % AMR_OLED_COLUMNS + OLED_COL_OFFSET);
        const uint8_t cursor[] = {0x00u, (uint8_t)(0xB0u | (offset / AMR_OLED_COLUMNS)),
                                  column & 15u, (uint8_t)(0x10u | (column >> 4))};
        uint8_t data[1u + AMR_OLED_CHUNK] = {0x40u};
        memcpy(data + 1, oled->pixels + offset, AMR_OLED_CHUNK);
        AmrI2cResult result = write(cursor, sizeof cursor, deadline);
        if (result == AMR_I2C_OK) result = write(data, sizeof data, deadline);
        if (result == AMR_I2C_OK) {
            memcpy(oled->sent + offset, data + 1, AMR_OLED_CHUNK);
            oled->valid[chunk / 8u] |= mask;
            oled->cursor = (uint8_t)((chunk + 1u) % AMR_OLED_CHUNKS);
            ++oled->chunks_sent;
        }
        return result;
    }
    return AMR_I2C_OK;
}

bool AmrOledSetWriting(AmrOled *oled, bool enable, bool standby, uint32_t now_ms)
{
    if (!standby || oled->writes_disabled == !enable) return false;
    oled->writes_disabled = !enable;
    oled->good_samples = 0u;
    ++oled->switch_count;
    oled->switch_ms = now_ms;
    oled->chunks_at_switch = oled->chunks_sent;
    return true;
}

void AmrOledService(AmrOled *oled, bool imu_ok, uint32_t cycle_us, uint32_t now_us, AmrOledWrite write)
{
    if (oled->writes_disabled) return;
    if (!imu_ok || cycle_us - oled->last_cycle_us > AMR_IMU_PERIOD_US + AMR_IMU_PERIOD_US / 2u)
        oled->good_samples = 0u;
    if (!imu_ok) return;
    oled->last_cycle_us = cycle_us;
    if (oled->good_samples < OLED_STABLE_SAMPLES) ++oled->good_samples;
    if (oled->good_samples < OLED_STABLE_SAMPLES ||
        (oled->paused && (int32_t)(now_us - oled->retry_at_us) < 0) ||
        now_us - cycle_us > AMR_IMU_PERIOD_US - IMU_RESERVE_US - OLED_BUDGET_US)
        return;

    const uint32_t deadline = now_us + OLED_BUDGET_US;
    AmrI2cResult result;
    if (oled->init_index < sizeof init / sizeof *init) {
        const uint8_t *command = init[oled->init_index];
        const uint8_t bytes[] = {0x00u, command[1], command[2]};
        result = write(bytes, command[0], deadline);
        if (result == AMR_I2C_OK) ++oled->init_index;
    } else {
        result = flush_changed_chunk(oled, deadline, write);
    }
    if (result == AMR_I2C_OK) {
        oled->paused = false;
        return;
    }
    ++oled->errors[result];
    oled->paused = true;
    oled->retry_at_us = now_us + OLED_RETRY_US;
    oled->good_samples = 0u;
    /* The module may have reset. Reconfigure it and repaint unknown pixels. */
    oled->init_index = oled->cursor = 0u;
    memset(oled->valid, 0, sizeof oled->valid);
}
