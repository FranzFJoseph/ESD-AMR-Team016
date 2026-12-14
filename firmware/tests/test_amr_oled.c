#include "amr_oled.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static AmrOled oled;
static uint32_t cycle, expected_deadline;
static unsigned calls, command_calls, data_calls;
static uint8_t last_cursor[4], last_data[AMR_OLED_CHUNK];
static AmrI2cResult fail_on_data;

static AmrI2cResult mock_write(const uint8_t *bytes, uint8_t size, uint32_t deadline)
{
    assert(deadline == expected_deadline);
    assert(deadline - cycle <= AMR_IMU_PERIOD_US - 1000u);
    ++calls;
    if (bytes[0] == 0x40u) {
        assert(size == 1u + AMR_OLED_CHUNK);
        memcpy(last_data, bytes + 1, sizeof last_data);
        ++data_calls;
        return fail_on_data;
    }
    assert(bytes[0] == 0u && size >= 2u && size <= 4u);
    if (size == 4u) memcpy(last_cursor, bytes, sizeof last_cursor);
    ++command_calls;
    return AMR_I2C_OK;
}

static void tick(bool imu_ok, uint32_t completion_offset)
{
    cycle += AMR_IMU_PERIOD_US;
    expected_deadline = cycle + completion_offset + 2600u;
    AmrOledService(&oled, imu_ok, cycle, cycle + completion_offset, mock_write);
}

static void reset(void)
{
    memset(&oled, 0, sizeof oled);
    calls = command_calls = data_calls = 0u;
    cycle = UINT32_MAX - 60000u;
    fail_on_data = AMR_I2C_OK;
}

static void complete_initial_frame(void)
{
    for (unsigned i = 0; i < 200u; ++i) tick(true, 1700u);
    assert(oled.chunks_sent == AMR_OLED_CHUNKS);
    assert(command_calls == 17u + AMR_OLED_CHUNKS);
    assert(data_calls == AMR_OLED_CHUNKS);
}

static void test_init_and_dirty_only(void)
{
    reset();
    complete_initial_frame();
    const unsigned before = calls;
    for (unsigned i = 0u; i < 30u; ++i) tick(true, 1800u);
    assert(calls == before);

    oled.pixels[15] = 0x31u;
    oled.pixels[128u * 7u + 121u] = 0x5Au;
    tick(true, 1750u);
    assert(calls == before + 2u);
    assert(last_cursor[1] == 0xB0u && last_cursor[2] == 10u && last_cursor[3] == 0x10u);
    assert(last_data[7] == 0x31u);
    tick(true, 1750u);
    assert(calls == before + 4u);
    assert(last_cursor[1] == 0xB7u && last_cursor[2] == 10u && last_cursor[3] == 0x17u);
    assert(last_data[1] == 0x5Au);
    tick(true, 1750u);
    assert(calls == before + 4u);
}

static void test_deadline_and_unstable_imu(void)
{
    reset();
    for (unsigned i = 0u; i < 25u; ++i) tick(true, 6500u);
    assert(calls == 0u);
    tick(false, 1750u);
    for (unsigned i = 0u; i < 15u; ++i) tick(true, 1750u);
    cycle += AMR_IMU_PERIOD_US; /* One TIM2 release went unserviced. */
    for (unsigned i = 0u; i < 19u; ++i) tick(true, 1750u);
    assert(calls == 0u);
    tick(true, 6400u);
    assert(command_calls == 1u && data_calls == 0u);
}

static void test_pause_and_repaint_after_error(void)
{
    reset();
    complete_initial_frame();
    oled.pixels[0] = 0x16u;
    fail_on_data = AMR_I2C_TIMEOUT;
    tick(true, 1750u);
    assert(oled.paused && oled.errors[AMR_I2C_TIMEOUT] == 1u);
    assert(oled.chunks_sent == AMR_OLED_CHUNKS && oled.sent[0] == 0u);

    const unsigned before = calls;
    fail_on_data = AMR_I2C_OK;
    for (unsigned i = 0u; i < 48u; ++i) tick(true, 1750u);
    assert(calls == before);
    tick(false, 1750u);
    for (unsigned i = 0u; i < 19u; ++i) tick(true, 1750u);
    assert(calls == before && oled.paused);
    tick(true, 1750u);
    assert(calls == before + 1u && !oled.paused);
    for (unsigned i = 0u; i < 17u; ++i) tick(true, 1750u);
    assert(oled.chunks_sent == AMR_OLED_CHUNKS + 1u && oled.sent[0] == 0x16u);
    assert(oled.errors[AMR_I2C_TIMEOUT] == 1u);
}

static void test_manual_write_switch(void)
{
    reset();
    assert(!AmrOledSetWriting(&oled, false, false, 12u));
    assert(!oled.writes_disabled && oled.switch_count == 0u);
    assert(AmrOledSetWriting(&oled, false, true, 15u));
    for (unsigned i = 0; i < 40u; ++i) tick(true, 1700u);
    assert(calls == 0u && oled.init_index == 0u);
    assert(!AmrOledSetWriting(&oled, true, false, 500u));
    assert(oled.writes_disabled && oled.switch_count == 1u && oled.switch_ms == 15u);
    assert(AmrOledSetWriting(&oled, true, true, 600u));
    complete_initial_frame();

    const unsigned before = calls;
    assert(AmrOledSetWriting(&oled, false, true, 2700u));
    assert(!AmrOledSetWriting(&oled, false, true, 2800u));
    assert(oled.switch_count == 3u && oled.switch_ms == 2700u);
    assert(oled.chunks_at_switch == AMR_OLED_CHUNKS);
    oled.pixels[0] = 0x22u;
    for (unsigned i = 0; i < 30u; ++i) tick(true, 1700u);
    assert(calls == before && oled.chunks_sent == AMR_OLED_CHUNKS);
    assert(AmrOledSetWriting(&oled, true, true, 3000u));
    for (unsigned i = 0; i < 19u; ++i) tick(true, 1700u);
    assert(calls == before);
    tick(true, 1700u);
    assert(calls == before + 2u && oled.sent[0] == 0x22u);
    assert(oled.switch_count == 4u && oled.switch_ms == 3000u);
    assert(oled.chunks_at_switch == AMR_OLED_CHUNKS && oled.chunks_sent == AMR_OLED_CHUNKS + 1u);
}

int main(void)
{
    test_init_and_dirty_only();
    puts("PASS display initialization, 8-byte updates, and no writes for an unchanged frame");
    test_deadline_and_unstable_imu();
    puts("PASS TIM2 deadline, rollover, and IMU stability gate");
    test_pause_and_repaint_after_error();
    puts("PASS OLED error accounting, pause, and retry after stable IMU");
    test_manual_write_switch();
    puts("PASS standby-only OLED ON/OFF/ON, no transfers while disabled, and switch telemetry");
    return 0;
}
