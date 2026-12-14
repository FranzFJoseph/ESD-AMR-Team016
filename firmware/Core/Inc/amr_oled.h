#ifndef AMR_OLED_H
#define AMR_OLED_H

#include <stdbool.h>
#include <stdint.h>

#define AMR_OLED_COLUMNS 128u
#define AMR_OLED_PAGES 8u
#define AMR_OLED_CHUNK 8u
#define AMR_OLED_CHUNKS (AMR_OLED_COLUMNS * AMR_OLED_PAGES / AMR_OLED_CHUNK)
#define AMR_IMU_PERIOD_US 10000u

typedef enum {
    AMR_I2C_OK, AMR_I2C_NACK, AMR_I2C_TIMEOUT, AMR_I2C_BUSY, AMR_I2C_OTHER,
    AMR_I2C_RESULT_COUNT
} AmrI2cResult;

typedef AmrI2cResult (*AmrOledWrite)(const uint8_t *bytes, uint8_t size, uint32_t deadline);

typedef struct {
    uint8_t pixels[AMR_OLED_COLUMNS * AMR_OLED_PAGES];
    uint8_t sent[AMR_OLED_COLUMNS * AMR_OLED_PAGES];
    uint8_t valid[AMR_OLED_CHUNKS / 8u];
    uint8_t cursor, init_index, good_samples;
    bool paused, writes_disabled;
    uint32_t last_cycle_us, retry_at_us;
    uint32_t chunks_sent, errors[AMR_I2C_RESULT_COUNT];
    uint32_t switch_count, switch_ms, chunks_at_switch;
} AmrOled;

/* Apply between I2C transactions. Returns true only for an actual change. */
bool AmrOledSetWriting(AmrOled *oled, bool enable, bool standby, uint32_t now_ms);

/* Called after handling the IMU sample. The display producer must publish a
 * whole page at once, with the bus task excluded during that copy. */
void AmrOledService(AmrOled *oled, bool imu_ok, uint32_t cycle_us, uint32_t now_us, AmrOledWrite write);

#endif
