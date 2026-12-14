/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   Block 4.5 — hardware bring-up self test
  *
  *  Target : NUCLEO-F446RE @ 84 MHz
  *  Tested : I2C1 (MPU-9250 + SSD1306), USART1 (RPLIDAR C1),
  *           UART4 (HC-04 BLE), ADC1 ch10/11/12 (three potentiometers)
  *
  *  Wiring
  *    I2C1  SCL = PB8 (D15)   SDA = PB9 (D14)   -> MPU + OLED in parallel
  *    USART1 TX = PA9 (D8)    RX  = PA10 (D2)   -> lidar TX/RX crossed, 460800
  *    UART4  TX = PA0 (A0)    RX  = PA1 (A1)    -> BLE RXD/TXD crossed, 921600
  *    ADC1  IN10 = PC0        IN11 = PC1        IN12 = PC2   -> OT1/OT2/OT3
  *    LED   PA5 ; SWO printf on PB3
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "oled_font.h"
#include "amr_oled.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "commands.h"
#include "nav.h"
#include "imu_heading.h"
#include "amr_config.h"
#include "amr_map.h"
#include "amr_maze.h"
#include "amr_plan.h"

/* ------------------------------------------------------------------ handles */
I2C_HandleTypeDef  hi2c1;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart4;
DMA_HandleTypeDef  hdma_usart1_rx;
DMA_HandleTypeDef  hdma_uart4_tx;

/* ------------------------------------------------------------------- macros */
#define LIDAR_HALF_SIZE  500u
#define LIDAR_BUF_SIZE   (2u * LIDAR_HALF_SIZE)
#define IMU_ADDR7        0x68u
#define IMU_ADDR         (IMU_ADDR7 << 1)
#define OLED_ADDR        (0x3C << 1)
#define TELEM_BAUD       921600u
#ifndef PART2_ENABLE_MOTORS
#define PART2_ENABLE_MOTORS 0
#endif
#ifndef PART2_WHEEL_MM
#define PART2_WHEEL_MM 68.0f
#define PART2_TRACK_MM 171.0f
/* Left and right are viewed facing the LiDAR end. */
#define PART2_CPR_L 1664.0f
#define PART2_CPR_R 1621.0f
#define PART2_MOTOR_L (-1)
#define PART2_MOTOR_R 1
#define PART2_IMU_SIGN 1
#endif

/* --------------------------- 底盘几何（可校准：转一圈看 odom 是否等于周长） */
#define WHEEL_MM         PART2_WHEEL_MM
#define TRACK_MM         PART2_TRACK_MM
#define MM_PER_TICK_L    (3.14159265f * WHEEL_MM / PART2_CPR_L)
#define MM_PER_TICK_R    (3.14159265f * WHEEL_MM / PART2_CPR_R)

/* --------------------------- 速度环增益（内环 PI，10 ms 一拍，单位 mm/s） */
#define KP_V             1.6f      /* 比例：每 1 mm/s 误差给多少 PWM */
#define KI_V             4.0f      /* 积分：每秒累积系数 */
#define V_MAX_MMS        250.0f    /* 直行最高线速度（电位器 OT1 满量程时） */
#define V_MIN_MMS        40.0f     /* 直行最低线速度（OT1 拧到 0 时） */
#define W_MAX_DPS        120.0f    /* 转向最高角速度（OT2 满量程时） */
#define W_MIN_DPS        20.0f     /* 转向最低角速度（OT2 拧到 0 时） */
#define AMR_SCAN_STALE_MS 350u
#define AMR_PLAN_INTERVAL_MS 300u
#define AMR_REPLAN_SETTLE_MS 350u
#define AMR_REPLAN_RELAX_MS 1500u
#define AMR_FRONTIER_MEMORY 16u
#define AMR_BLOCKED_MEMORY 12u

/* ---------------------------------------------------------------- variables */
static uint8_t  lidar_buf[LIDAR_BUF_SIZE];
static volatile uint32_t lidar_cb    = 0;
static volatile uint32_t lidar_err   = 0;
static volatile uint32_t lidar_lost_blocks = 0;
static volatile uint32_t lidar_queue_drop = 0;
static volatile uint32_t lidar_drop  = 0;
static volatile uint32_t lidar_scan_attempts = 0;
static volatile uint32_t lidar_restarts = 0;
static volatile uint32_t lidar_last_uart_error = 0;
static volatile uint8_t lidar_receiving = 0;

static uint8_t  imu_ok   = 0;
static AmrOled oled;
static int8_t oled_write_request = -1;
/* Restored 2026-12-11: K2 free exploration. The OLED carrier key starts the
 * depth-first walk with no exit cell; the flag ends it when the maze is done. */
static volatile bool explore_active;
static void key2_log(const char *what, int level);
static AmrI2cResult imu_result;
static uint32_t imu_i2c_errors[AMR_I2C_RESULT_COUNT], imu_sample_gap_max;
static volatile uint32_t imu_cycle_us;

static uint8_t  i2c_found[8];
static uint8_t  i2c_count = 0;

/* ---------------------------------------------------------------- prototypes */
void SystemClock_Config(void);
void Error_Handler(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void uart4_init(void);
static void uart4_rx_start(void);

static void adc_init(void);
static uint16_t adc_read(uint8_t ch);

static uint32_t microseconds(void);
static void i2c_bus_recover(void);
static HAL_StatusTypeDef imu_read(uint8_t reg, uint8_t *buf, uint16_t n);
static bool imu_configure(void);

/* --------------------------------------------------------- RTOS objects ---- */
osMessageQueueId_t Q_Lidar;      /* DMA 半缓冲描述符 */
osMessageQueueId_t Q_Cmd;        /* 蓝牙指令 (x,y)/STOP */
osMessageQueueId_t Q_Path;       /* 路径点 */
osSemaphoreId_t    Sem_IMU;      /* TIM2 10 ms -> IMU 任务 */

typedef struct { uint32_t sequence; uint32_t tick; uint8_t half; } LidarChunk_t;
#define PATH_EXIT_RETREAT 'U' /* Internal guarded retreat, never a BLE motion command. */
typedef struct {
    AmrTurnProof proof;
    uint32_t last_rear_tick;
    unsigned attempts;
    bool corrected, backing, used;
} TurnRecovery;
/* Count accepted, stationary sweeps only. EXP-034 recovered at sweep 187. */
enum { TURN_TRY_RETREAT = 6u, TURN_WAIT_LIMIT = 220u };
typedef struct {
    Cmd_t command;
    NavPath path;
    NavPose reverse_origin;
    uint32_t sequence, origin_revision;
    uint32_t trims_sequence;
    uint8_t fault;
    bool verified_turn;
} PathMessage;
typedef struct {
    AmrScan scan, nearest;
    NavPose odom;
    float x_travel, y_travel, yaw_travel;
    uint32_t tick;
    bool moving;
} ScanMessage;
typedef struct { uint32_t revision; int16_t x_cell, y_cell, heading_deg; } MazeOrigin;
enum { AMR_IDLE, AMR_OUTBOUND, AMR_AT_EXIT, AMR_RETURN, AMR_COMPLETE, AMR_STOPPED, AMR_FAILED,
       AMR_GOTO, AMR_RECOVERING };
enum { AMR_OK, AMR_NO_EXIT, AMR_NOT_READY, AMR_NOT_AT_START, AMR_NO_ROUTE, AMR_TIME_LIMIT,
       AMR_CONTROL_FAULT, AMR_NO_HOME, AMR_REPLANNING, AMR_RECOVERY_BLOCKED };
typedef struct {
    uint32_t scans, matches, exit_ms, return_ms, scan_tick;
    int16_t shift_mm, turn_mdeg, residual_mm;
    uint8_t state, reason, round_trip, route;
    int16_t exit_x_mm, exit_y_mm;
    int16_t home_x_mm, home_y_mm;
    bool home_set;
} AmrStatus;
typedef struct {
    uint32_t run, board_ms, scans;
    AmrMazeSelection selection;
    const char *reason;
} PlanDiagnostic;
enum { PLAN_DIAGNOSTIC_SLOTS = 8u, PLAN_WAIT_LOG_MS = 500u };
typedef struct { uint32_t count, last, period, max; } TaskTiming;
enum { TIME_IMU, TIME_LIDAR, TIME_RX, TIME_PLAN, TIME_POSE,
       TIME_TRACK, TIME_MOTOR, TIME_OLED, TIME_TX, TIMING_COUNT };
enum { NAV_IDLE, NAV_RUNNING, NAV_DONE, NAV_STOPPED, NAV_FAULT, NAV_IMU_WAIT, NAV_BENCH, NAV_LIDAR_STOP };
enum { FAULT_NONE, FAULT_PATH, FAULT_CONTROL, FAULT_TIMEOUT, FAULT_IMU,
       FAULT_STALL_LEFT, FAULT_STALL_RIGHT, FAULT_STALL_BOTH, FAULT_OBSTACLE, FAULT_LIDAR_STALE,
       FAULT_LIDAR_BLIND, FAULT_MAP_STALE };
enum { IMU_WAIT_LINK, IMU_CALIBRATING, IMU_READY };
typedef struct {
    Cmd_t command;
    uint32_t path_sequence;
    uint8_t state, index, count, fault;
    bool imu_ready;
    uint8_t imu_state;
    uint8_t motion;
    int16_t ticks_l, ticks_r, pwm_l, pwm_r;
    NavLidarHit obstacle_stop;
} NavReport;
typedef struct {
    uint32_t run;
    int16_t reference_l, reference_r, actual_l, actual_r;
    int16_t gyro_yaw10, fused_yaw10, bias_mdps;
    bool braking;
} ControlReport;
static TaskTiming timings[TIMING_COUNT];
static volatile uint32_t cmd_drop, path_drop, imu_sem_full, imu_errors, rx_drop;
static volatile uint32_t imu_bus_recoveries;
static ImuSampleRun imu_samples;
static volatile float imu_yaw = NAV_INITIAL_YAW_RAD;
static volatile float imu_bias_dps;
static volatile bool imu_calibrated;
static volatile uint32_t newest_command;
static NavPose raw_pose = { .yaw_rad = NAV_INITIAL_YAW_RAD };
static NavTransform map_transform;
static uint32_t pivot_fixes;
static float pivot_yaw_sum;
static MazeOrigin maze_origin;
static AmrMap occupancy;
static ScanMessage latest_scan;
static bool scan_pending;
static AmrStatus amr_status;
static PlanDiagnostic plan_log[PLAN_DIAGNOSTIC_SLOTS];
static unsigned plan_log_read, plan_log_write;
static uint8_t grid_row[AMR_MAP_SIZE];
static uint8_t grid_row_number;
static uint32_t grid_version, grid_consumed, path_version;
static PathMessage published_path;
static NavReport nav_report;
static ControlReport control_report;
static NavLidarStatus lidar_status;

/* 里程计（mm / 度），Task_Ctrl 每 10 ms 更新 */
static float odom_x, odom_y, odom_th_deg;

/* UART4 收蓝牙指令 */
static uint8_t rx_ring[256];
static volatile uint16_t rx_head, rx_tail;
static volatile bool rx_discard;
enum { TX_CAPACITY = 768u };
static uint8_t tx_lines[TX_CAPACITY];
static uint16_t tx_size;
static uint8_t ble_dma_payload[TX_CAPACITY];
#if !PART2_ENABLE_MOTORS
static uint8_t usb_dma_payload[TX_CAPACITY];
#endif

static volatile int16_t  s_ax, s_ay, s_az, s_gz;
static volatile uint16_t s_mv1, s_mv2, s_mv3;
static volatile uint32_t s_imu_frames, s_scan_frames, s_lidar_chunks;
static volatile uint32_t s_map_pkts;      /* 已发出的点云包数 */

static osThreadId_t hTaskIMU, hTaskLidar, hTaskCtrl, hTaskUI;
static osThreadId_t hTaskRx, hTaskPlan, hTaskTx;
#define OVERFLOW_MAGIC 0xA632DE00u
static volatile uint32_t overflow_marker __attribute__((section(".noinit")));
static unsigned boot_flags, previous_overflow;

static void Task_IMU(void *arg);
static void Task_Lidar(void *arg);
static void Task_Ctrl(void *arg);
static void Task_UI(void *arg);
static void Task_Rx(void *arg);
static void Task_Plan(void *arg);
static void Task_Tx(void *arg);
static void tim2_init_10ms(void);
static void motor_init(void);
static void motor_set(int16_t l, int16_t r);
static void motor_brake(void);

/* ================================================================ SSD1306 ==*/
static void oled_render_page(uint8_t row, const char *text)
{
    uint8_t page[AMR_OLED_COLUMNS] = {0};
    for (unsigned col = 0; col < AMR_OLED_COLUMNS / 6u && *text; ++col) {
        const unsigned char c = (unsigned char)*text++;
        const unsigned glyph = (c >= 32u && c <= 126u ? c : '?') - 32u;
        memcpy(page + col * 6u, font6x8[glyph], 6u);
    }
    taskENTER_CRITICAL();
    memcpy(oled.pixels + row * AMR_OLED_COLUMNS, page, sizeof page);
    taskEXIT_CRITICAL();
}

/* ==================================================================== ADC ==*/
static void adc_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    g.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);

    ADC->CCR   = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;  /* PCLK2/4 = 21 MHz */
    ADC1->CR1  = 0;
    ADC1->CR2  = 0;
    /* 84 cycles for channels 10 through 13. */
    ADC1->SMPR1 = (4u << 0) | (4u << 3) | (4u << 6) | (4u << 9);
    ADC1->SQR1  = 0;                    /* 1 conversion in the sequence */
    ADC1->CR2  |= ADC_CR2_ADON;
    HAL_Delay(2);
}

static uint16_t adc_read(uint8_t ch)
{
    uint32_t guard = 0;

    ADC1->SQR3 = (uint32_t)ch;
    ADC1->CR2 |= ADC_CR2_SWSTART;

    while ((ADC1->SR & ADC_SR_EOC) == 0u) {
        if (++guard > 200000u) return 0xFFFFu;
    }
    return (uint16_t)(ADC1->DR & 0x0FFFu);
}

/* =================================================================== I2C ===*/
static void i2c_scan(void)
{
    i2c_count = 0;
    for (uint8_t a = 0x08u; a < 0x78u; a++) {
        if (!AMR_ENABLE_OLED && (a == (OLED_ADDR >> 1) || a == 0x3Du)) continue;
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 1, 3) == HAL_OK) {
            if (i2c_count < sizeof(i2c_found)) i2c_found[i2c_count++] = a;
        }
    }
}

/* 总线被从机拉住时的恢复：9 个 SCL 时钟 + STOP，然后重新初始化 I2C1。
   只读一个字节能成功、读一串就失败、失败后一直 BUSY，就是这种情形。 */
static void i2c_bus_recover(void)
{
    GPIO_InitTypeDef g = {0};
    volatile uint32_t d;
    uint32_t i;

    HAL_I2C_DeInit(&hi2c1);

    g.Pin   = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);      /* SDA 拉高 */

    for (i = 0u; i < 9u; i++) {                              /* 9 个时钟 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        for (d = 0; d < 80u; d++) { }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (d = 0; d < 80u; d++) { }
    }

    /* STOP：SCL 高时 SDA 由低变高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (d = 0; d < 80u; d++) { }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    for (d = 0; d < 80u; d++) { }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);

    MX_I2C1_Init();
    HAL_Delay(1);
}

static bool i2c_wait_bus_idle(void)
{
    const uint32_t started = microseconds();
    while (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY)) {
        if (microseconds() - started >= 300u) return false;
    }
    return true;
}

static HAL_StatusTypeDef i2c_finish_transfer(HAL_StatusTypeDef status)
{
    /* Some HAL polling timeouts return while the peripheral still owns the bus. */
    if (status != HAL_OK && __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_MSL)) {
        SET_BIT(hi2c1.Instance->CR1, I2C_CR1_STOP);
    }
    const bool idle = i2c_wait_bus_idle();
    return status == HAL_OK && !idle ? HAL_BUSY : status;
}

static HAL_StatusTypeDef imu_finish(HAL_StatusTypeDef status)
{
    const uint32_t error = HAL_I2C_GetError(&hi2c1);
    if (status == HAL_OK) imu_result = AMR_I2C_OK;
    else if (status == HAL_BUSY) imu_result = AMR_I2C_BUSY;
    else if (error & HAL_I2C_ERROR_AF) imu_result = AMR_I2C_NACK;
    else if (status == HAL_TIMEOUT || (error & HAL_I2C_ERROR_TIMEOUT)) imu_result = AMR_I2C_TIMEOUT;
    else imu_result = AMR_I2C_OTHER;
    return status;
}

/* At 100 kHz a 14-byte burst takes under 2 ms under normal conditions. */
static HAL_StatusTypeDef imu_read(uint8_t reg, uint8_t *buf, uint16_t n)
{
    if (!i2c_wait_bus_idle()) return imu_finish(HAL_BUSY);
    const HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, IMU_ADDR, reg,
                                                     I2C_MEMADD_SIZE_8BIT, buf, n, 8u);
    return imu_finish(i2c_finish_transfer(status));
}

static bool imu_write(uint8_t reg, uint8_t *buf, uint16_t n)
{
    if (!i2c_wait_bus_idle()) return imu_finish(HAL_BUSY) == HAL_OK;
    return imu_finish(i2c_finish_transfer(HAL_I2C_Mem_Write(&hi2c1, IMU_ADDR, reg,
                      I2C_MEMADD_SIZE_8BIT, buf, n, 5u))) == HAL_OK;
}

static bool imu_configure(void)
{
    uint8_t who, wake = 1u, axes = 0u, verify[5];
    /* 100 Hz, gyro DLPF, +/-250 dps and +/-2 g match the conversion factors. */
    uint8_t settings[5] = {9u, 3u, 0u, 0u, 3u};
    return imu_read(0x75u, &who, 1u) == HAL_OK &&
           (who == 0x70u || who == 0x71u || who == 0x73u) &&
           imu_write(0x6Bu, &wake, 1u) &&
           imu_write(0x6Cu, &axes, 1u) &&
           imu_write(0x19u, settings, sizeof settings) &&
           imu_read(0x19u, verify, sizeof verify) == HAL_OK &&
           memcmp(settings, verify, sizeof settings) == 0;
}

/* A single absolute deadline covers both OLED messages, including STOP.
 * HAL's polling transmit has a separate 25 ms BUSY wait, longer than an IMU period. */
#define OLED_I2C_ERROR_FLAGS (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR | I2C_SR1_TIMEOUT)

static AmrI2cResult oled_wait_flag(uint32_t flag, uint32_t deadline)
{
    while ((int32_t)(microseconds() - deadline) < 0) {
        const uint32_t status = I2C1->SR1;
        if (status & I2C_SR1_AF) return AMR_I2C_NACK;
        if (status & I2C_SR1_TIMEOUT) return AMR_I2C_TIMEOUT;
        if (status & OLED_I2C_ERROR_FLAGS) return AMR_I2C_OTHER;
        if (status & flag) return AMR_I2C_OK;
    }
    return AMR_I2C_TIMEOUT;
}

static bool oled_wait_idle(uint32_t deadline)
{
    do {
        if ((int32_t)(microseconds() - deadline) >= 0) return false;
    } while ((I2C1->SR2 & I2C_SR2_BUSY) || (I2C1->CR1 & (I2C_CR1_STOP | I2C_CR1_START)));
    return true;
}

static AmrI2cResult oled_write(const uint8_t *bytes, uint8_t size, uint32_t deadline)
{
    if ((int32_t)(microseconds() - deadline) >= 0) return AMR_I2C_TIMEOUT;
    if (!oled_wait_idle(deadline)) return AMR_I2C_BUSY;
    SET_BIT(I2C1->CR1, I2C_CR1_START);
    AmrI2cResult result = oled_wait_flag(I2C_SR1_SB, deadline);
    if (result == AMR_I2C_OK) {
        I2C1->DR = OLED_ADDR;
        result = oled_wait_flag(I2C_SR1_ADDR, deadline);
    }
    if (result == AMR_I2C_OK) {
        (void)I2C1->SR2; /* SR1 then SR2 clears ADDR before writing data. */
        for (uint8_t i = 0; i < size && result == AMR_I2C_OK; ++i) {
            result = oled_wait_flag(I2C_SR1_TXE, deadline);
            if (result == AMR_I2C_OK) I2C1->DR = bytes[i];
        }
        if (result == AMR_I2C_OK) result = oled_wait_flag(I2C_SR1_BTF, deadline);
    }
    if (I2C1->SR2 & I2C_SR2_MSL) MODIFY_REG(I2C1->CR1, I2C_CR1_START, I2C_CR1_STOP);
    else CLEAR_BIT(I2C1->CR1, I2C_CR1_START);
    __HAL_I2C_CLEAR_FLAG(&hi2c1, OLED_I2C_ERROR_FLAGS);
    if (!oled_wait_idle(deadline)) return result == AMR_I2C_OK ? AMR_I2C_TIMEOUT : result;

    /* Standard-mode bus-free time between this STOP and the next START. */
    const uint32_t free_since = microseconds();
    while (microseconds() - free_since < 5u) {
        if ((int32_t)(microseconds() - deadline) >= 0) return AMR_I2C_TIMEOUT;
    }
    return result;
}

/* =============================================================== UART4 ==== */
static void uart4_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    g.Pin       = GPIO_PIN_0 | GPIO_PIN_1;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOA, &g);

    huart4.Instance          = UART4;
    huart4.Init.BaudRate     = TELEM_BAUD;
    huart4.Init.WordLength   = UART_WORDLENGTH_8B;
    huart4.Init.StopBits     = UART_STOPBITS_1;
    huart4.Init.Parity       = UART_PARITY_NONE;
    huart4.Init.Mode         = UART_MODE_TX_RX;
    huart4.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart4.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart4) != HAL_OK) Error_Handler();

    hdma_uart4_tx.Instance                 = DMA1_Stream4;
    hdma_uart4_tx.Init.Channel             = DMA_CHANNEL_4;
    hdma_uart4_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_uart4_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_uart4_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_uart4_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart4_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_uart4_tx.Init.Mode                = DMA_NORMAL;
    hdma_uart4_tx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_uart4_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_uart4_tx) != HAL_OK) Error_Handler();

    __HAL_LINKDMA(&huart4, hdmatx, hdma_uart4_tx);
}

#if !PART2_ENABLE_MOTORS
static void uart2_bench_init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_2 | GPIO_PIN_3, .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_PULLUP, .Speed = GPIO_SPEED_FREQ_HIGH, .Alternate = GPIO_AF7_USART2
    };
    HAL_GPIO_Init(GPIOA, &pins);
    USART2->BRR = (HAL_RCC_GetPCLK1Freq() + 57600u) / 115200u;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    DMA1_Stream6->CR = DMA_CHANNEL_4 | DMA_MEMORY_TO_PERIPH | DMA_MINC_ENABLE;
    DMA1_Stream6->PAR = (uint32_t)&USART2->DR;
    HAL_NVIC_SetPriority(USART2_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}
#endif

static void uart4_rx_start(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    SET_BIT(UART4->CR1, USART_CR1_RXNEIE);
}

static void receive_byte(uint8_t ch, bool failed)
{
    const uint16_t head = rx_head;
    const uint16_t next = (head + 1u) & 255u;
    if (failed || next == rx_tail) {
        ++rx_drop;
        rx_discard = true;
    } else {
        rx_ring[head] = ch;
        __DMB();
        rx_head = next;
    }
    if (failed || ch == '\n' || ch == '\r' || rx_discard) {
        (void)osThreadFlagsSet(hTaskRx, 1u);
    }
}

/* ================================================================= TIM2 ==== */
/* 100 Hz (10 ms)：PSC=83 -> 1 MHz，ARR=9999 -> 100 Hz。不依赖 HAL TIM 模块。 */
static void tim2_init_10ms(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    TIM2->PSC = 84u - 1u;
    TIM2->ARR = AMR_IMU_PERIOD_US - 1u;
    TIM2->CNT = 0u;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR  = 0u;
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->CR1  = TIM_CR1_CEN;

    /* 必须 >= configMAX_SYSCALL_INTERRUPT_PRIORITY(默认 5)，否则 ISR 里
       调 FreeRTOS API 会触发 configASSERT。数值越大优先级越低。 */
    HAL_NVIC_SetPriority(TIM2_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

void TIM2_IRQHandler(void)
{
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR = ~TIM_SR_UIF;
        imu_cycle_us = microseconds() - TIM2->CNT;
        if (osSemaphoreRelease(Sem_IMU) != osOK) ++imu_sem_full;
    }
}

/* ================================================================ tasks ==== */

static void init_left_encoder(void);
static void init_right_encoder(void);
static int16_t left_encoder_count(void);
static int16_t right_encoder_count(void);
static bool mission_active(uint8_t state);

/* Read the controller snapshot and both command queues in one critical section. */
static bool oled_standby(void)
{
    return !mission_active(amr_status.state) &&
           (nav_report.state == NAV_IDLE || nav_report.state == NAV_STOPPED ||
            nav_report.state == NAV_DONE) && nav_report.command.id == newest_command &&
           nav_report.pwm_l == 0 && nav_report.pwm_r == 0 && !control_report.braking &&
           abs(control_report.actual_l) <= 15 && abs(control_report.actual_r) <= 15 &&
           osMessageQueueGetCount(Q_Cmd) == 0u && osMessageQueueGetCount(Q_Path) == 0u;
}

static const osThreadAttr_t attrIMU = {
    .name = "IMU", .stack_size = 1536u, .priority = osPriorityHigh1 };
static const osThreadAttr_t attrLidar = {
    .name = "LIDAR", .stack_size = 2048u, .priority = osPriorityAboveNormal };
static const osThreadAttr_t attrCtrl = {
    .name = "CTRL", .stack_size = 3072u, .priority = osPriorityHigh2 };
static const osThreadAttr_t attrUI = {
    .name = "OLED", .stack_size = 1536u, .priority = osPriorityBelowNormal };
static const osThreadAttr_t attrRx = {
    .name = "BLE_RX", .stack_size = 1536u, .priority = osPriorityHigh3 };
static const osThreadAttr_t attrPlan = {
    .name = "SLAM_PLAN", .stack_size = 8192u, .priority = osPriorityNormal1 };
static const osThreadAttr_t attrTx = {
    .name = "BLE_TX", .stack_size = 3072u, .priority = osPriorityBelowNormal1 };

static uint32_t microseconds(void) { return TIM5->CNT; }

static void init_measurement_clock(void)
{
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->PSC = 83u;
    TIM5->ARR = UINT32_MAX;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 = TIM_CR1_CEN;
}

static uint32_t timing_begin(unsigned task)
{
    uint32_t now = microseconds();
    taskENTER_CRITICAL();
    TaskTiming *entry = &timings[task];
    if (entry->count) entry->period = now - entry->last;
    entry->last = now;
    ++entry->count;
    taskEXIT_CRITICAL();
    return now;
}

static void timing_end(unsigned task, uint32_t start)
{
    const uint32_t elapsed = microseconds() - start;
    taskENTER_CRITICAL();
    if (elapsed > timings[task].max) timings[task].max = elapsed;
    taskEXIT_CRITICAL();
}

static void wait_period(uint32_t *deadline, uint32_t period)
{
    const uint32_t now = osKernelGetTickCount();
    *deadline += period;
    if ((int32_t)(*deadline - now) <= 0) *deadline = now + period;
    (void)osDelayUntil(*deadline);
}

/* ---- HAL 时基改用 TIM6：SysTick 已被 FreeRTOS 接管，若不换时基，
        HAL_GetTick() 永远不涨，所有带超时的 HAL 阻塞调用（I2C/UART）
        都会变成死循环。TIM6 中断只做 HAL_IncTick()。 ---- */
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)TickPriority;
    const uint32_t bus = HAL_RCC_GetPCLK1Freq();
    const uint32_t timer_clock = (RCC->CFGR & RCC_CFGR_PPRE1) == 0u ? bus : 2u * bus;
    TIM6->PSC = timer_clock / 1000000u - 1u;
    TIM6->ARR  = 1000u - 1u;     /* 1 kHz -> 1 ms */
    TIM6->CNT  = 0;
    TIM6->EGR  = TIM_EGR_UG;
    TIM6->SR   = 0;
    TIM6->DIER = TIM_DIER_UIE;
    TIM6->CR1  = TIM_CR1_CEN;

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    return HAL_OK;
}

void TIM6_DAC_IRQHandler(void)
{
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR = ~TIM_SR_UIF;
        HAL_IncTick();
    }
}

/* IMU：100 Hz，由 TIM2 信号量驱动，读 MPU 并换算 */
static void Task_IMU(void *arg)
{
    (void)arg;
    uint8_t raw[14];
    unsigned failed = 0u;
    ImuHeading heading;
    ImuHeadingInit(&heading, NAV_INITIAL_YAW_RAD);
    int16_t rest_l = left_encoder_count(), rest_r = right_encoder_count();
    uint32_t previous = 0u, next_probe = 0u;
    for (;;) {
        (void)osSemaphoreAcquire(Sem_IMU, osWaitForever);
        if (AMR_ENABLE_OLED) {
            /* Only the task that owns I2C1 can commit a change, between transfers. */
            taskENTER_CRITICAL();
            if (oled_write_request >= 0) {
                (void)AmrOledSetWriting(&oled, oled_write_request != 0, oled_standby(), osKernelGetTickCount());
                oled_write_request = -1;
            }
            taskEXIT_CRITICAL();
        }
        const uint32_t cycle = AMR_ENABLE_OLED ? imu_cycle_us : 0u;
        const uint32_t start = timing_begin(TIME_IMU);
        if (!imu_ok && (int32_t)(start - next_probe) < 0) {
            timing_end(TIME_IMU, start);
            if (AMR_ENABLE_OLED) AmrOledService(&oled, false, cycle, start, oled_write);
            continue;
        }
        /* sole runtime owner of I2C1, including recovery and display writes */
        if (!imu_ok) {
            i2c_bus_recover();
            ++imu_bus_recoveries;
            imu_ok = imu_configure();
            next_probe = start + 500000u;
        }
        const bool ok = imu_ok && imu_read(0x3Bu, raw, sizeof raw) == HAL_OK;
        if (ok) {
            failed = 0u;
            const uint32_t now = microseconds();
            /* A healthy stream can probe on the next tick if it later fails. */
            next_probe = now;
            const uint32_t dt = now - previous;
            if (previous != 0u && dt > imu_sample_gap_max) imu_sample_gap_max = dt;
            previous = now;
            const int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
            const int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
            const int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
            const int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);
            const int16_t now_l = left_encoder_count(), now_r = right_encoder_count();
            taskENTER_CRITICAL();
            const bool stopped = nav_report.state != NAV_RUNNING &&
                                 !control_report.braking &&
                                 nav_report.pwm_l == 0 && nav_report.pwm_r == 0;
            const float odom_yaw = raw_pose.yaw_rad;
            taskEXIT_CRITICAL();
            const bool wheels_still = abs((int16_t)(now_l - rest_l)) <= 2 &&
                                      abs((int16_t)(now_r - rest_r)) <= 2;
            if (!stopped || !wheels_still) {
                rest_l = now_l;
                rest_r = now_r;
            }
            /* During a gap the controller propagated heading using wheel odometry. */
            if (dt > IMU_SAMPLE_MAX_AGE_US) {
                heading.yaw_rad = NAV_INITIAL_YAW_RAD + PART2_IMU_SIGN * (odom_yaw - NAV_INITIAL_YAW_RAD);
            }
            const float vx = (float)ax / 16384.0f;
            const float vy = (float)ay / 16384.0f;
            const float vz = (float)az / 16384.0f;
            ImuHeadingUpdate(&heading, (float)gz / 131.0f,
                             vx * vx + vy * vy + vz * vz, dt, stopped, wheels_still);
            taskENTER_CRITICAL();
            s_ax = ax;
            s_ay = ay;
            s_az = az;
            s_gz = gz;
            ++s_imu_frames;
            imu_calibrated = heading.calibrated;
            imu_bias_dps = heading.bias_dps;
            imu_yaw = NAV_INITIAL_YAW_RAD + (float)PART2_IMU_SIGN * (heading.yaw_rad - NAV_INITIAL_YAW_RAD);
            if (imu_yaw > 3.14159265f) imu_yaw -= 6.28318531f;
            if (imu_yaw < -3.14159265f) imu_yaw += 6.28318531f;
            ImuSampleObserve(&imu_samples, now);
            taskEXIT_CRITICAL();
        } else {
            taskENTER_CRITICAL();
            ImuSampleMiss(&imu_samples);
            taskEXIT_CRITICAL();
            ++imu_errors;
            ++imu_i2c_errors[imu_result == AMR_I2C_OK ? AMR_I2C_OTHER : imu_result];
            if (imu_ok && ++failed >= 3u) {
                imu_ok = false;
                failed = 0u;
                /* Keep the backoff if the last recovery never yielded a sample. */
                taskENTER_CRITICAL();
                const float odom_yaw = raw_pose.yaw_rad;
                imu_calibrated = false;
                imu_samples = (ImuSampleRun){0};
                taskEXIT_CRITICAL();
                ImuHeadingInit(&heading, NAV_INITIAL_YAW_RAD + PART2_IMU_SIGN * (odom_yaw - NAV_INITIAL_YAW_RAD));
            }
        }
        timing_end(TIME_IMU, start);
        if (AMR_ENABLE_OLED) AmrOledService(&oled, ok, cycle, microseconds(), oled_write);
    }
}
/* USART1 RX 使用循环 DMA。输入为空时保持监听，绝不循环发送 STOP/SCAN。 */
static bool lidar_start_receive(void)
{
    lidar_receiving = 0u;
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    const HAL_StatusTypeDef stopped = HAL_UART_AbortReceive(&huart1);
    if (stopped != HAL_OK || HAL_DMA_GetState(&hdma_usart1_rx) != HAL_DMA_STATE_READY) {
        if (HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK || HAL_UART_AbortReceive(&huart1) != HAL_OK) {
            return false;
        }
    }
    (void)osMessageQueueReset(Q_Lidar);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    HAL_NVIC_ClearPendingIRQ(USART1_IRQn);
    lidar_receiving = 1u;
    if (HAL_UART_Receive_DMA(&huart1, lidar_buf, LIDAR_BUF_SIZE) != HAL_OK) {
        lidar_receiving = 0u;
        return false;
    }
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    return true;
}

static void lidar_send_scan(void)
{
    uint8_t command[2] = {0xA5u, 0x20u};
    ++lidar_scan_attempts;
    (void)HAL_UART_Transmit(&huart1, command, sizeof command, 3u);
}

static bool lidar_dma_writes_half(uint8_t half)
{
    const uint32_t remaining = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    const uint8_t active_half = (remaining > LIDAR_HALF_SIZE) ? 0u : 1u;
    return remaining == 0u || active_half == half;
}

static bool lidar_copy_finished_half(LidarChunk_t chunk, uint8_t *out)
{
    const uint32_t now = osKernelGetTickCount();
    /* At 460800 8N1 a half takes at least 10.85 ms to fill. Reject pending
       descriptors and reject a copy crossing the next DMA half boundary. */
    if (!lidar_receiving || now - chunk.tick >= 10u ||
        chunk.sequence != lidar_cb || lidar_dma_writes_half(chunk.half)) {
        return false;
    }
    __DMB();
    memcpy(out, lidar_buf + chunk.half * LIDAR_HALF_SIZE, LIDAR_HALF_SIZE);
    __DMB();
    return lidar_receiving && osKernelGetTickCount() - chunk.tick < 10u &&
           chunk.sequence == lidar_cb && !lidar_dma_writes_half(chunk.half);
}

/* ================= 点云：解析 + 经蓝牙上发 =================
   5 字节一个样点：b0 = S/!S/quality，b1 = C+angle[14:8]，b2 = angle[7:0]，
   b3 = dist[7:0]，b4 = dist[15:8]（dist_q2，单位 1/4 mm）。
   按 5 度一个桶累积成 72 个角度桶，每桶保留最靠近中心角的回波。
   每圈发布整圈快照：
     S <起始角度> <d0> ... <d11>     12 个桶一包，共 6 包
   距离单位 mm，0 表示该角度无回波。ASCII 格式由遥测任务发送。 */
#define MAP_BINS      72
#define MAP_BIN_DEG   5
#define MAP_PKT_BINS  12

static const uint8_t MAP_DESC[7] = {0xA5u, 0x5Au, 0x05u, 0x00u, 0x00u, 0x40u, 0x81u};
static uint16_t map_bin[MAP_BINS];      /* 每个 5 度桶中心角附近的回波，单位 mm */
static uint16_t map_bin_delta[MAP_BINS];
static uint16_t map_latest[MAP_BINS];
typedef struct { int x_mm, y_mm, th_cdeg; } ScanAnchor;
static ScanAnchor map_anchor0, map_anchor1;
static AmrScan slam_bins, turn_bins;
static uint16_t slam_bin_delta[AMR_SCAN_BINS];
static NavPose sweep_start;
static uint32_t sweep_origin_revision;
static int16_t sweep_ticks_l, sweep_ticks_r;
static bool     map_pending;
static bool     map_complete_revolution;
static volatile uint8_t map_lock;      /* 最近收到有效测距帧 */
static uint8_t  map_didx   = 0;         /* 描述符匹配进度 */
static uint8_t  map_smp[5];
static uint8_t  map_slen   = 0;
static NavLidarGuard lidar_guard;

static ScanAnchor scan_anchor(NavPose pose)
{
    return (ScanAnchor){(int)lroundf(pose.x_m * 1000.0f), (int)lroundf(pose.y_m * 1000.0f),
                        (int)lroundf(pose.yaw_rad * 572.957795f)};
}

static void dma_send(USART_TypeDef *port, DMA_Stream_TypeDef *stream, uint8_t *owned, uint32_t flags)
{
    if (!tx_size || (stream->CR & DMA_SxCR_EN)) return;
    memcpy(owned, tx_lines, tx_size);
    DMA1->HIFCR = flags;
    stream->PAR = (uint32_t)&port->DR;
    stream->M0AR = (uint32_t)owned;
    stream->NDTR = tx_size;
    SET_BIT(port->CR3, USART_CR3_DMAT);
    SET_BIT(stream->CR, DMA_SxCR_EN);
}

/* Task_Tx is the sole transmitter. */
static void uart4_tx_bytes(const uint8_t *bytes, uint16_t size)
{
    if (size <= TX_CAPACITY - tx_size) {
        memcpy(tx_lines + tx_size, bytes, size);
        tx_size += size;
    }
}

static void flush_telemetry(void)
{
    /* A busy DMA used to fall through and clear tx_size, so the lines just
     * queued — including A and M — were thrown away and never sent. */
    if ((DMA1_Stream4->CR & DMA_SxCR_EN) != 0u) return;
#if !PART2_ENABLE_MOTORS
    if ((DMA1_Stream6->CR & DMA_SxCR_EN) != 0u) return;
#endif
    dma_send(UART4, DMA1_Stream4, ble_dma_payload, 0x3Du);
#if !PART2_ENABLE_MOTORS
    dma_send(USART2, DMA1_Stream6, usb_dma_payload, 0x3Du << 16u);
#endif
    tx_size = 0u;
}

static void map_send_scan(uint32_t origin_revision)
{
    uint16_t bins[MAP_BINS];
    ScanAnchor start_pose, end_pose;
    char buf[96];
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool pending = map_pending && maze_origin.revision == origin_revision;
    if (pending) {
        memcpy(bins, map_latest, sizeof bins);
        start_pose = map_anchor0;
        end_pose = map_anchor1;
        map_pending = false;
    }
    __set_PRIMASK(mask);
    if (!pending) {
        return;
    }
    /* Pose at the beginning and end of this revolution, so the page does not
     * draw the sweep at the pose that arrives after the car has moved. */
    int n = snprintf(buf, sizeof buf, "L %d %d %d %d %d %d\r\n",
                     start_pose.x_mm, start_pose.y_mm, start_pose.th_cdeg,
                     end_pose.x_mm, end_pose.y_mm, end_pose.th_cdeg);
    if (n > 0 && (size_t)n < sizeof buf) uart4_tx_bytes((const uint8_t *)buf, (uint16_t)n);

    for (uint8_t k = 0; k < (uint8_t)(MAP_BINS / MAP_PKT_BINS); k++) {
        int n = snprintf(buf, sizeof buf, "S %u", (unsigned)(k * MAP_PKT_BINS * MAP_BIN_DEG));

        for (uint8_t i = 0; i < (uint8_t)MAP_PKT_BINS; i++) {
            n += snprintf(buf + n, sizeof buf - (size_t)n, " %u",
                          (unsigned)bins[k * MAP_PKT_BINS + i]);
        }
        n += snprintf(buf + n, sizeof buf - (size_t)n, "\r\n");
        uart4_tx_bytes((const uint8_t *)buf, (uint16_t)n);
        s_map_pkts++;
    }
}

static void clear_scan_bins(void)
{
    memset(map_bin, 0, sizeof map_bin);
    memset(map_bin_delta, 0xFF, sizeof map_bin_delta);
    memset(&slam_bins, 0, sizeof slam_bins);
    memset(&turn_bins, 0, sizeof turn_bins);
    memset(slam_bin_delta, 0xFF, sizeof slam_bin_delta);
}

static void reset_lidar_parser(void)
{
    NavLidarResetSweep(&lidar_guard);
    taskENTER_CRITICAL();
    lidar_status = lidar_guard.status;
    scan_pending = false;
    map_pending = false;
    taskEXIT_CRITICAL();
    map_lock = 0u;
    map_didx = 0u;
    map_slen = 0u;
    map_complete_revolution = false;
    clear_scan_bins();
}

static void publish_lidar_revolution(uint32_t tick)
{
    taskENTER_CRITICAL();
    const NavPose end = raw_pose;
    const NavTransform transform = map_transform;
    const int16_t ticks_l = nav_report.ticks_l, ticks_r = nav_report.ticks_r;
    const uint32_t origin_revision = maze_origin.revision;
    taskEXIT_CRITICAL();
    const float turn = remainderf(end.yaw_rad - sweep_start.yaw_rad, 6.283185307f);
    const bool same_origin = map_complete_revolution && sweep_origin_revision == origin_revision;
    if (same_origin && lidar_guard.status.ready &&
        lidar_guard.status.scan_tick == tick && fabsf(turn) < 0.27f) {
        taskENTER_CRITICAL();
        latest_scan.scan = slam_bins;
        latest_scan.nearest = turn_bins;
        latest_scan.odom = (NavPose){ (sweep_start.x_m + end.x_m) * 0.5f,
                                     (sweep_start.y_m + end.y_m) * 0.5f,
                                     sweep_start.yaw_rad + turn * 0.5f };
        latest_scan.x_travel = end.x_m - sweep_start.x_m;
        latest_scan.y_travel = end.y_m - sweep_start.y_m;
        latest_scan.yaw_travel = turn;
        latest_scan.tick = tick;
        latest_scan.moving = abs((int16_t)(ticks_l - sweep_ticks_l)) >= 2 ||
                             abs((int16_t)(ticks_r - sweep_ticks_r)) >= 2;
        scan_pending = true;
        taskEXIT_CRITICAL();
    }
    if (same_origin) {
        map_anchor0 = scan_anchor(NavMapPose(sweep_start, transform));
        map_anchor1 = scan_anchor(NavMapPose(end, transform));
    }
    sweep_start = end;
    sweep_origin_revision = origin_revision;
    sweep_ticks_l = ticks_l;
    sweep_ticks_r = ticks_r;
    if (same_origin) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        memcpy(map_latest, map_bin, sizeof map_latest);
        map_pending = true;
        __set_PRIMASK(mask);
        ++s_scan_frames;
    }
    clear_scan_bins();
    map_complete_revolution = true;
}

static void lidar_parse(const uint8_t *p, uint16_t n, uint32_t tick_ms)
{
    for (uint16_t i = 0; i < n; i++) {
        const uint8_t byte = p[i];
        if (byte == MAP_DESC[map_didx]) {
            if (++map_didx == sizeof MAP_DESC) {
                reset_lidar_parser();
                continue;
            }
        } else {
            map_didx = (byte == MAP_DESC[0]) ? 1u : 0u;
        }
        map_smp[map_slen++] = byte;
        if (map_slen < 5u) continue;

        {
            uint8_t  s0  = map_smp[0];
            uint16_t ang = (uint16_t)(((uint16_t)map_smp[2] << 7) | (uint16_t)(map_smp[1] >> 1));

            /* S/inverse-S complement, angle check bit and Q6 angle range. */
            const uint8_t sync = s0 & 0x03u;
            if ((sync != 1u && sync != 2u) || (map_smp[1] & 1u) == 0u || ang >= NAV_LIDAR_FULL_TURN_Q6) {
                if (map_lock) {
                    reset_lidar_parser();
                }
                memmove(map_smp, map_smp + 1u, sizeof map_smp - 1u);
                map_slen = 4u;
                continue;
            }

            map_slen = 0u;
            map_lock = 1u;                            /* 已同步（诊断用） */

            {
                /* Standard SCAN uses quarter-millimetres. Keep a nonzero
                 * below-range return distinct from a missing return. */
                const uint16_t dq2 = (uint16_t)(((uint16_t)map_smp[4] << 8) | (uint16_t)map_smp[3]);
                const uint8_t quality = s0 >> 2;
                uint16_t dmm = (uint16_t)(dq2 >> 2);
                if (dq2 != 0u && dmm == 0u) dmm = 1u;
                dmm = NavLidarCorrectRange(dmm);
                const uint16_t guard_mm = dmm;
                if (dmm > 0u && dmm < AMR_LIDAR_MIN_MAP_MM) dmm = 0u;
                const bool map_usable = NavLidarObserve(&lidar_guard, ang, dmm, quality, sync == 1u,
                                                        tick_ms, PART2_LIDAR_FRONT_Q6);
                if (sync == 1u) publish_lidar_revolution(tick_ms);
                if (quality >= AMR_LIDAR_MIN_QUALITY && dq2 != 0u && guard_mm <= 12000u) {
                    const unsigned width = NAV_LIDAR_FULL_TURN_Q6 / AMR_SCAN_BINS;
                    const unsigned angle = NavLidarBodyAngleQ6(ang, PART2_LIDAR_FRONT_Q6);
                    uint16_t *near = &turn_bins.distance_mm[((angle + width / 2u) / width) % AMR_SCAN_BINS];
                    /* A sub-minimum return can veto a repair but cannot prove clearance. */
                    const uint16_t range = guard_mm ? guard_mm : 1u;
                    if (!*near || range < *near) *near = range;
                }
                if (map_usable) {
                    /* A side wall is oblique to most rays in a bin. Keeping the
                     * shortest return and drawing it on the centre ray bows that
                     * wall inward. Keep the return nearest the centre ray. */
                    const unsigned display_width = 64u * MAP_BIN_DEG;
                    const unsigned display_bin = ang / display_width;
                    const unsigned display_centre = display_bin * display_width + display_width / 2u;
                    NavLidarStoreCentreSample(&map_bin[display_bin], &map_bin_delta[display_bin], dmm,
                                              NavLidarAngleDeltaQ6(ang, (uint16_t)display_centre));
                    /* The sensor angle increases clockwise. Match in the robot's CCW frame. */
                    const unsigned angle = NavLidarBodyAngleQ6(ang, PART2_LIDAR_FRONT_Q6);
                    const unsigned bin_width = NAV_LIDAR_FULL_TURN_Q6 / AMR_SCAN_BINS;
                    const unsigned slot = ((angle + bin_width / 2u) / bin_width) % AMR_SCAN_BINS;
                    const unsigned slot_centre = (slot * bin_width) % NAV_LIDAR_FULL_TURN_Q6;
                    NavLidarStoreCentreSample(&slam_bins.distance_mm[slot], &slam_bin_delta[slot], dmm,
                                              NavLidarAngleDeltaQ6((uint16_t)angle, (uint16_t)slot_centre));
                }
            }
        }
    }
    taskENTER_CRITICAL();
    lidar_status = lidar_guard.status;
    taskEXIT_CRITICAL();
}


static void Task_Lidar(void *arg)
{
    (void)arg;
    uint8_t copy[LIDAR_HALF_SIZE];
    uint32_t last_sequence = 0u;
    uint32_t backoff_ticks = 250u;
    uint32_t last_scan_tick = osKernelGetTickCount();
    bool have_sequence = false;
    bool have_stream = false;
    const uint32_t first_scan_count = s_scan_frames;
    LidarChunk_t chunk;

    /* Match DMA priority so HAL's UART error path and DMA handler do not nest. */
    HAL_NVIC_SetPriority(USART1_IRQn, 6u, 0u);

    for (;;) {
        if (!lidar_receiving) {
            reset_lidar_parser();
            have_sequence = false;
            if (!lidar_start_receive()) {
                ++lidar_restarts;
                (void)osDelay(backoff_ticks);
                if (backoff_ticks < 2000u) backoff_ticks *= 2u;
                continue;
            }
        }

        if (osMessageQueueGet(Q_Lidar, &chunk, NULL, 100u) == osOK) {
            const uint32_t started = timing_begin(TIME_LIDAR);
            if (!lidar_copy_finished_half(chunk, copy)) {
                ++lidar_lost_blocks;
                have_sequence = false;
                reset_lidar_parser();
            } else {
                if (have_sequence && chunk.sequence != last_sequence + 1u) {
                    reset_lidar_parser();
                }
                lidar_parse(copy, sizeof copy, chunk.tick);
                last_sequence = chunk.sequence;
                have_sequence = true;
                ++s_lidar_chunks;
                if (s_scan_frames != first_scan_count) {
                    have_stream = true;
                }
                if (map_lock) {
                    backoff_ticks = 250u;
                }
            }
            timing_end(TIME_LIDAR, started);
        }
        lidar_drop = lidar_queue_drop + lidar_lost_blocks;

        if (!lidar_receiving) {
            /* Recover the receiver after UART/DMA errors without moving the motor. */
            ++lidar_restarts;
            (void)osDelay(backoff_ticks);
            if (backoff_ticks < 2000u) backoff_ticks *= 2u;
            continue;
        }

        const uint32_t now = osKernelGetTickCount();
        /* First listen for an active scan. One extra SCAN is allowed after a
           six-second startup grace. A silent port then stays listening. */
        if (!have_stream &&
            ((lidar_scan_attempts == 0u && now - last_scan_tick >= 400u) ||
             (lidar_scan_attempts == 1u && now - last_scan_tick >= 6000u))) {
            last_scan_tick = now;
            lidar_send_scan();
        }
    }
}


static void submit_command(Cmd_t cmd)
{
    if (cmd.kind == 'O') {
        if (AMR_ENABLE_OLED) {
            taskENTER_CRITICAL();
            if (oled_standby()) oled_write_request = (int8_t)cmd.a;
            taskEXIT_CRITICAL();
        }
        return;
    }
    const bool setting = cmd.kind == 'X' || cmd.kind == 'M' || cmd.kind == 'Z';
    taskENTER_CRITICAL();
    if (!setting) ++newest_command;
    cmd.id = newest_command;
    if (osMessageQueuePut(Q_Cmd, &cmd, 0u, 0u) != osOK) {
        ++cmd_drop;
        if (!setting) {
            (void)osMessageQueueReset(Q_Cmd);
            (void)osMessageQueuePut(Q_Cmd, &cmd, 0u, 0u);
        }
    }
    taskEXIT_CRITICAL();
}

static void Task_Rx(void *arg)
{
    (void)arg;
    uart4_rx_start();
#if !PART2_ENABLE_MOTORS
    SET_BIT(USART2->CR1, USART_CR1_RXNEIE);
#endif
    char line[40];
    size_t length = 0u;
    bool discard = false;
    for (;;) {
        (void)osThreadFlagsWait(1u, osFlagsWaitAny, osWaitForever);
        const uint32_t start = timing_begin(TIME_RX);
        for (;;) {
            taskENTER_CRITICAL();
            if (rx_discard) {
                rx_tail = rx_head;
                rx_discard = false;
                discard = true;
                length = 0u;
                taskEXIT_CRITICAL();
                submit_command((Cmd_t){ .kind = 'S' });
                continue;
            }
            const uint16_t tail = rx_tail;
            if (tail == rx_head) {
                taskEXIT_CRITICAL();
                break;
            }
            const uint8_t byte = rx_ring[tail];
            rx_tail = (tail + 1u) & 255u;
            taskEXIT_CRITICAL();
            if (byte == '\r' || byte == '\n') {
                if (!discard && length != 0u) {
                    Cmd_t parsed;
                    line[length] = '\0';
                    if (ParseVehicleCommand(line, &parsed)) submit_command(parsed);
                }
                discard = false;
                length = 0u;
            } else if (byte == 0u || length + 1u >= sizeof line) {
                discard = true;
            } else if (!discard) {
                line[length++] = (char)byte;
            }
        }
        timing_end(TIME_RX, start);
    }
}

static uint32_t queue_path(PathMessage *path, char kind)
{
    path->command.kind = kind;
    if (kind != 'G' && kind != 'P' && kind != PATH_EXIT_RETREAT) path->path.count = 0u;
    path->sequence = ++path_version;
    path->origin_revision = maze_origin.revision;
    if (osMessageQueuePut(Q_Path, path, 0u, 0u) != osOK) {
        ++path_drop;
        (void)osMessageQueueReset(Q_Path);
        (void)osMessageQueuePut(Q_Path, path, 0u, 0u);
    }
    return path->sequence;
}

static uint32_t queue_retreat(PathMessage *route, const NavPose *odom, const NavPose *start)
{
    route->verified_turn = false;
    route->reverse_origin = *odom;
    route->path.count = 1u;
    route->path.points[0] = NavReverseEnd(start);
    route->command.a = (int16_t)lroundf(1000.f * route->path.points[0].x_m);
    route->command.b = (int16_t)lroundf(1000.f * route->path.points[0].y_m);
    return queue_path(route, PATH_EXIT_RETREAT);
}

static bool update_slam(AmrStatus *status, bool *stationary)
{
    ScanMessage frame;
    taskENTER_CRITICAL();
    const bool pending = scan_pending;
    if (pending) {
        frame = latest_scan;
        scan_pending = false;
    }
    taskEXIT_CRITICAL();
    if (!pending) return false;

    occupancy.turn_scan = frame.nearest;
    occupancy.turn_tick = frame.tick;
    NavTransform correction = map_transform;
    if (!AmrMapUpdateOdom(&occupancy, &frame.scan, frame.odom, &correction, frame.moving,
                          frame.x_travel, frame.y_travel, frame.yaw_travel)) {
        /* A turn often rejects the sweep so the walls stay thin. The lidar
         * is still alive, so this must not look like a lost map. */
        status->scan_tick = frame.tick;
        return false;
    }
    taskENTER_CRITICAL();
    map_transform = correction;
    if (occupancy.heading_anchored && occupancy.icp_rotation_rad != 0.0f) {
        ++pivot_fixes;
        pivot_yaw_sum += occupancy.icp_rotation_rad;
    }
    taskEXIT_CRITICAL();
    status->scan_tick = frame.tick;
    status->scans = occupancy.scans;
    status->matches = occupancy.icp_accepted;
    status->shift_mm = (int16_t)lroundf(1000.0f * occupancy.icp_translation_m);
    status->turn_mdeg = (int16_t)lroundf(57295.7795f * occupancy.icp_rotation_rad);
    status->residual_mm = (int16_t)lroundf(1000.0f * occupancy.icp_residual_m);
    *stationary = !frame.moving;
    return true;
}

static bool mission_active(uint8_t state)
{
    return state == AMR_OUTBOUND || state == AMR_AT_EXIT || state == AMR_RETURN ||
           state == AMR_GOTO || state == AMR_RECOVERING;
}

static bool set_maze_origin(Cmd_t cmd, NavPose odom, NavPose anchor)
{
    const NavTransform alignment = NavAlignPose(odom, anchor);
    const NavPose aligned = NavMapPose(odom, alignment);
    taskENTER_CRITICAL();
    const bool accepted = !control_report.braking && abs(control_report.actual_l) <= 15 &&
                          abs(control_report.actual_r) <= 15 && nav_report.pwm_l == 0 &&
                          nav_report.pwm_r == 0 && nav_report.state != NAV_RUNNING &&
                          nav_report.state != NAV_IMU_WAIT && osMessageQueueGetCount(Q_Path) == 0u;
    if (accepted) {
        uint32_t revision = maze_origin.revision + 1u;
        if (revision == 0u) revision = 1u;
        maze_origin = (MazeOrigin){revision, cmd.a, cmd.b, cmd.heading_deg};
        map_transform = alignment;
        pivot_fixes = 0u;
        pivot_yaw_sum = 0.0f;
        odom_x = 1000.0f * aligned.x_m;
        odom_y = 1000.0f * aligned.y_m;
        odom_th_deg = 57.2957795f * aligned.yaw_rad;
        scan_pending = false;
        map_pending = false;
        grid_consumed = grid_version;
    }
    taskEXIT_CRITICAL();
    if (accepted) {
        AmrMapReset(&occupancy);
        occupancy.heading_anchored = true;
    }
    return accepted;
}

static void remember_blocked_step(AmrPlanBlockedStep *blocked, uint8_t *count,
                                  const NavPose *pose, const NavPath *path, uint16_t waypoint)
{
    AmrPlanBlockedStep step;
    if (!AmrPlanFirstStep(pose, path, waypoint, &step)) return;
    for (uint8_t i = 0; i < *count; ++i) {
        if (blocked[i].cell == step.cell && blocked[i].direction == step.direction) return;
    }
    if (*count == AMR_BLOCKED_MEMORY) {
        memmove(blocked, blocked + 1, (AMR_BLOCKED_MEMORY - 1u) * sizeof *blocked);
        --*count;
    }
    blocked[(*count)++] = step;
}

static const char *route_start_rejection(const NavLidarStatus *scan, const NavPose *pose,
                                         const NavPath *path)
{
    return AmrPlanStartRejection(&occupancy, scan, pose, path, TRACK_MM * 0.001f);
}

/* The planner never waits for telemetry. Preserve pending attempts until sent. */
static void record_plan_diagnostic(uint32_t run, uint32_t now, uint32_t scans,
                                    AmrMazeSelection selection, const char *reason)
{
    taskENTER_CRITICAL();
    const unsigned next = (plan_log_write + 1u) % PLAN_DIAGNOSTIC_SLOTS;
    if (next != plan_log_read) {
        plan_log[plan_log_write] = (PlanDiagnostic){run, now, scans, selection, reason};
        plan_log_write = next;
    }
    taskEXIT_CRITICAL();
}

static AmrPlanResult plan_mission_route(const NavPose *pose, NavPoint goal, uint8_t leg,
                                        const NavPoint *frontiers, uint8_t frontier_count,
                                        const AmrPlanBlockedStep *blocked, uint8_t blocked_count,
                                        NavPath *path)
{
    /* Known-free straight lines are taken inside the planner. Unknown goals remain reachable. */
    AmrPlanResult result = AmrPlanRouteAvoiding(&occupancy, pose, goal, leg == AMR_OUTBOUND,
                                               frontiers, frontier_count, blocked, blocked_count, path);
    if (result != AMR_PLAN_NONE && !AmrPlanPathClear(&occupancy, pose, path, 0u)) return AMR_PLAN_NONE;
    return result;
}

static void Task_Plan(void *arg)
{
    (void)arg;
    AmrMapReset(&occupancy);
    AmrStatus status = { .round_trip = 1u, .exit_x_mm = AMR_EXIT_X_MM, .exit_y_mm = AMR_EXIT_Y_MM };
    PathMessage route = {0};
    AmrPlanResult suspended_plan = AMR_PLAN_NONE;
    NavPoint home = {0}, target = {0};
    AmrMazeWalls walls = {0};
    AmrMazeSearch maze = {0};
    AmrMazeStraight straight = {0};
    /* Planner-owned encoder history, outside the RTOS stack. Freeze on arrival. */
    static NavReverseHistory approach;
    TurnRecovery turn = {0};
    unsigned retreats = 0u, retreat_scans = 0u;
    NavPoint frontiers[AMR_FRONTIER_MEMORY];
    AmrPlanBlockedStep blocked[AMR_BLOCKED_MEMORY];
    uint8_t next_row = 0u, leg = AMR_IDLE, frontier_count = 0u, blocked_count = 0u;
    uint32_t deadline = osKernelGetTickCount(), stage_start = deadline;
    uint32_t next_plan = deadline, running_sequence = 0u;
    uint32_t replan_since = deadline, settle_until = deadline;
    uint32_t next_wait_log = deadline;
    bool prefix_only = false;
    bool imu_rescan_pending = false;
    for (;;) {
        wait_period(&deadline, 25u);
        const uint32_t started = timing_begin(TIME_PLAN);
        bool stationary_sweep = false;
        const bool painted_sweep = update_slam(&status, &stationary_sweep);
        taskENTER_CRITICAL();
        const NavPose odom_at_plan = raw_pose;
        const NavReport control = nav_report;
        const ControlReport wheel = control_report;
        const NavLidarStatus scan = lidar_status;
        uint32_t command_id = newest_command;
        const bool row_consumed = grid_version == grid_consumed;
        taskEXIT_CRITICAL();
        if (painted_sweep && occupancy.heading_anchored && control.imu_ready)
            AmrMazeObserveWalls(&walls, &occupancy);
        NavPose start = NavMapPose(odom_at_plan, map_transform);
        const uint32_t now = osKernelGetTickCount();
        bool ready = control.imu_ready && lidar_receiving && NavLidarFresh(&scan, now) &&
                     status.scans >= 2u && now - status.scan_tick <= AMR_SCAN_STALE_MS;

        const bool stopped = !wheel.braking && abs(wheel.actual_l) <= 15 && abs(wheel.actual_r) <= 15;

        Cmd_t cmd;
        bool origin_rejected = false;
        while (osMessageQueueGet(Q_Cmd, &cmd, NULL, 0u) == osOK) {
            if (cmd.kind == 'Z') {
                if (mission_active(status.state)) {
                    origin_rejected = true;
                    continue;
                }
                const NavPose anchor = {cmd.a * AMR_MAZE_CELL_MM * 0.001f,
                                        cmd.b * AMR_MAZE_CELL_MM * 0.001f,
                                        cmd.heading_deg * 0.01745329252f};
                if (!set_maze_origin(cmd, odom_at_plan, anchor)) {
                    origin_rejected = true;
                    continue;
                }
                home = (NavPoint){anchor.x_m, anchor.y_m};
                walls = (AmrMazeWalls){0};
                maze = (AmrMazeSearch){0};
                turn = (TurnRecovery){0};
                approach.count = 0u;
                retreats = retreat_scans = 0u;
                status = (AmrStatus){.state = AMR_IDLE, .round_trip = status.round_trip,
                                     .exit_x_mm = status.exit_x_mm, .exit_y_mm = status.exit_y_mm,
                                     .home_x_mm = (int16_t)(cmd.a * AMR_MAZE_CELL_MM),
                                     .home_y_mm = (int16_t)(cmd.b * AMR_MAZE_CELL_MM), .home_set = true};
                start = anchor;
                next_row = 0u;
                running_sequence = 0u;
                suspended_plan = AMR_PLAN_NONE;
                ready = false;
                route = (PathMessage){.command = cmd};
                (void)queue_path(&route, 'I');
                continue;
            }
            if (cmd.kind == 'X' || cmd.kind == 'M') {
                if (mission_active(status.state)) continue;
                status.reason = AMR_OK;
                if (cmd.kind == 'M') status.round_trip ^= 1u;
                else if (abs(cmd.a) <= 3500 && abs(cmd.b) <= 3500) {
                    status.exit_x_mm = cmd.a;
                    status.exit_y_mm = cmd.b;
                } else status.reason = AMR_NO_EXIT;
                continue;
            }
            if (cmd.id != newest_command) continue;
            command_id = cmd.id;
            const bool home_at_exit = cmd.kind == 'H' && maze.active &&
                maze.depth > 1u && maze.stack[maze.depth - 1u] == maze.goal &&
                (status.state == AMR_AT_EXIT || status.state == AMR_COMPLETE || leg == AMR_RETURN);
            route = (PathMessage){ .command = cmd };
            turn = (TurnRecovery){0};
            running_sequence = 0u;
            suspended_plan = AMR_PLAN_NONE;
            prefix_only = false;
            imu_rescan_pending = false;
            if (!home_at_exit) {
                maze.active = false;
                approach.count = 0u;
                retreats = 0u;
            }
            retreat_scans = 0u;
            straight = (AmrMazeStraight){0};
            status.route = AMR_PLAN_NONE;
            status.reason = AMR_OK;
            explore_active = false;
            stage_start = next_plan = now;
            next_wait_log = now;
            frontier_count = blocked_count = 0u;
            status.state = cmd.kind == 'S' ? AMR_STOPPED : AMR_IDLE;
            if (cmd.kind == 'A' || cmd.kind == 'H' || cmd.kind == 'G' || cmd.kind == 'E') {
                if (cmd.kind == 'H' && !status.home_set) status.reason = AMR_NO_HOME;
                else if (!ready || origin_rejected) status.reason = AMR_NOT_READY;
                else if (cmd.kind == 'A' && maze_origin.revision != 0u &&
                         hypotf(start.x_m - home.x_m, start.y_m - home.y_m) > AMR_ORIGIN_START_TOLERANCE_M)
                    status.reason = AMR_NOT_AT_START;
                if (status.reason != AMR_OK) {
                    status.state = AMR_FAILED;
                    (void)queue_path(&route, 'S');
                } else if (cmd.kind == 'A') {
                    if (maze_origin.revision == 0u) {
                        home = (NavPoint){start.x_m, start.y_m};
                        status.home_x_mm = (int16_t)lroundf(1000.0f * home.x_m);
                        status.home_y_mm = (int16_t)lroundf(1000.0f * home.y_m);
                        status.home_set = true;
                    }
                    target = (NavPoint){0.001f * status.exit_x_mm, 0.001f * status.exit_y_mm};
                    if (maze_origin.revision != 0u) (void)AmrMazeStart(&maze, home, target);
                    maze.round_trip = status.round_trip != 0u;
                    status.state = leg = AMR_OUTBOUND;
                    status.exit_ms = status.return_ms = 0u;
                } else if (cmd.kind == 'H') {
                    status.state = leg = AMR_RETURN;
                    target = home;
                    status.return_ms = 0u;
                    if (home_at_exit) {
                        /* A repeated HOME can arrive during the retreat. Keep the
                         * original track and budget; wait for a measured stop. */
                        (void)queue_path(&route, 'I');
                        status.state = AMR_RECOVERING;
                        status.reason = AMR_REPLANNING;
                        AmrMazeBeginRescan(&maze);
                        settle_until = next_plan = now + AMR_REPLAN_SETTLE_MS;
                    }
                } else if (cmd.kind == 'E') {
                    /* K2: walk the maze with no exit in mind, visit every cell. */
                    if (!AmrMazeStartExplore(&maze, (NavPoint){start.x_m, start.y_m})) {
                        status.state = AMR_FAILED;
                        status.reason = AMR_NOT_READY;
                        (void)queue_path(&route, 'S');
                        key2_log("explore", 0);          /* refused, see log */
                    } else {
                        explore_active = true;
                        maze.round_trip = false;
                        target = (NavPoint){start.x_m, start.y_m};
                        status.state = leg = AMR_OUTBOUND;
                        status.exit_ms = status.return_ms = 0u;
                        key2_log("explore", 1);          /* running */
                    }
                } else {
                    status.state = leg = AMR_GOTO;
                    target = (NavPoint){0.001f * cmd.a, 0.001f * cmd.b};
                }
            } else {
                (void)queue_path(&route, cmd.kind);
            }
        }

        if (mission_active(status.state) && route.command.id == command_id) {
            /* Freeze the outbound track at the exit for the existing exit
             * manoeuvre. Elsewhere record both legs, never the retreat itself. */
            if (!control.imu_ready && status.state != AMR_AT_EXIT &&
                !(leg == AMR_RETURN && maze.depth && maze.stack[maze.depth-1u] == maze.goal))
                approach.count = 0u;
            if (maze.active && status.state != AMR_AT_EXIT && !turn.backing &&
                (leg == AMR_OUTBOUND || (leg == AMR_RETURN && maze.depth &&
                 maze.stack[maze.depth-1u] != maze.goal)) &&
                control.imu_ready && control.command.id == command_id)
                NavReverseHistoryRecord(&approach, &odom_at_plan);
            if (maze.active && running_sequence != 0u && control.path_sequence == running_sequence &&
                route.command.kind == 'P')
                (void)AmrMazeCommitStraight(&straight, &maze, &walls, control.index);
            if (running_sequence != 0u && control.path_sequence == running_sequence &&
                route.command.kind == PATH_EXIT_RETREAT) {
                /* A retreat is never a DFS arrival. Re-acquire the same parent
                 * from the measured stop, including after a protective brake. */
                const float remaining = NavReverseRemaining(&route.reverse_origin, &odom_at_plan);
                if (control.state != NAV_RUNNING || !ready ||
                    !AmrPlanReverseClear(&occupancy, &start, fmaxf(0.0f, remaining), false)) {
                    const bool done = control.state == NAV_DONE;
                    const char *event = turn.backing ?
                        (done ? "turn_retreat_done" : "turn_retreat_stopped") :
                        (done ? "exit_retreat_done" : "exit_retreat_stopped");
                    record_plan_diagnostic(command_id, now, status.scans, AmrMazeSelectedEdge(&maze, &walls), event);
                    if (turn.backing) {
                        turn.backing = false;
                        approach.count = 0u;
                    } else if (!done) retreats = AMR_EXIT_MAX_RETREATS;
                    (void)queue_path(&route, 'I');
                    running_sequence = 0u;
                    status.state = AMR_RECOVERING;
                    status.reason = AMR_REPLANNING;
                    status.route = AMR_PLAN_NONE;
                    AmrMazeBeginRescan(&maze);
                    retreat_scans = 0u;
                    settle_until = next_plan = now + AMR_REPLAN_SETTLE_MS;
                }
            } else if (running_sequence != 0u && control.path_sequence == running_sequence &&
                maze.active && control.state == NAV_FAULT && control.fault == FAULT_IMU) {
                /* The controller has stopped. Keep the current DFS step intact. */
                running_sequence = 0u;
                status.state = AMR_RECOVERING;
                status.reason = AMR_REPLANNING;
                status.route = AMR_PLAN_NONE;
                imu_rescan_pending = true;
            } else if (running_sequence != 0u && control.path_sequence == running_sequence &&
                control.state == NAV_RUNNING && control.index < route.path.count &&
                ((maze.active && AmrMazeStepHasWall(&maze, &walls)) ||
                 (route.verified_turn && (control.motion == NAV_MOTION_LEFT || control.motion == NAV_MOTION_RIGHT) &&
                  (!ready || !AmrPlanLiveTurnSafe(&occupancy,now))) ||
                 !AmrPlanMotionClear(&occupancy, &start, (NavMotion)control.motion) ||
                 !AmrPlanActiveSegmentClear(&occupancy, &start, &route.path, control.index))) {
                /* Brake as soon as the latest map blocks the body's remaining sweep. */
                if (maze.active) AmrMazeBeginRescan(&maze);
                else remember_blocked_step(blocked, &blocked_count, &start, &route.path, control.index);
                PathMessage hold = {.command = route.command};
                (void)queue_path(&hold, 'I');
                status.state = AMR_RECOVERING;
                status.reason = AMR_REPLANNING;
                status.route = AMR_PLAN_NONE;
                running_sequence = 0u;
                replan_since = now;
                settle_until = next_plan = now + AMR_REPLAN_SETTLE_MS;
            } else if (!ready && running_sequence != 0u) {
                /* Keep the checked route through a brief gap between usable scans. */
            } else if (status.state == AMR_AT_EXIT) {
                if (now - stage_start >= 500u && stopped) {
                    status.state = leg = AMR_RETURN;
                    target = home;
                    stage_start = next_plan = now;
                    frontier_count = blocked_count = 0u;
                }
            } else if (running_sequence != 0u && control.path_sequence == running_sequence) {
                if (control.state == NAV_DONE) {
                    running_sequence = 0u;
                    next_plan = now + AMR_PLAN_INTERVAL_MS;
                    if (maze.active) {
                        AmrMazeArrive(&maze, &walls);
                        turn = (TurnRecovery){0};
                        next_plan = now;
                    } else if (prefix_only) {
                        status.state = AMR_RECOVERING;
                        status.reason = AMR_REPLANNING;
                        replan_since = now;
                        settle_until = next_plan = now + AMR_REPLAN_SETTLE_MS;
                    } else if (status.route == AMR_PLAN_GOAL) {
                        if (leg == AMR_OUTBOUND) {
                            status.exit_ms = now - stage_start;
                            status.state = status.round_trip ? AMR_AT_EXIT : AMR_COMPLETE;
                            stage_start = now;
                        } else if (leg == AMR_RETURN) {
                            status.return_ms = now - stage_start;
                            status.state = AMR_COMPLETE;
                        } else {
                            status.state = AMR_COMPLETE;
                        }
                    } else if (status.route == AMR_PLAN_FRONTIER && route.path.count != 0u) {
                        if (frontier_count == AMR_FRONTIER_MEMORY) {
                            memmove(frontiers, frontiers + 1, (AMR_FRONTIER_MEMORY - 1u) * sizeof *frontiers);
                            --frontier_count;
                        }
                        frontiers[frontier_count++] = route.path.points[route.path.count - 1u];
                    }
                    status.route = AMR_PLAN_NONE;
                } else if (control.state == NAV_LIDAR_STOP &&
                           (control.fault == FAULT_OBSTACLE || control.fault == FAULT_LIDAR_BLIND)) {
                    if (maze.active) AmrMazeBeginRescan(&maze);
                    else remember_blocked_step(blocked, &blocked_count, &start, &route.path, control.index);
                    status.state = AMR_RECOVERING;
                    status.reason = AMR_REPLANNING;
                    status.route = AMR_PLAN_NONE;
                    running_sequence = 0u;
                    replan_since = now;
                    settle_until = next_plan = now + AMR_REPLAN_SETTLE_MS;
                } else if (control.state == NAV_FAULT || control.state == NAV_LIDAR_STOP) {
                    /* Wheels already stopped for a sensor fault. Keep the mission
                     * alive and issue the same goal again once the car is still. */
                    running_sequence = 0u;
                    status.reason = AMR_REPLANNING;
                    status.state = AMR_RECOVERING;
                    if (maze.active) {
                        AmrMazeBeginRescan(&maze);
                        settle_until = next_plan = now + AMR_REPLAN_SETTLE_MS;
                    } else {
                        next_plan = now + AMR_PLAN_INTERVAL_MS;
                    }
                } else if (maze.active && painted_sweep && control.state == NAV_RUNNING &&
                           control.index + 1u == route.path.count &&
                           AmrMazeRefreshStop(&maze, &walls, &occupancy, &start, leg == AMR_RETURN,
                                              &straight, &route.path)) {
                    /* Replace the final point while preserving the tracker's progress. */
                    route.trims_sequence = running_sequence;
                    running_sequence = queue_path(&route, 'P');
                    route.trims_sequence = 0u;
                    if (maze.reserved)
                        record_plan_diagnostic(command_id,now,status.scans,AmrMazeSelectedEdge(&maze,&walls),
                                               "paired_route_queued");
                }
            }

            const bool recovering = status.state == AMR_RECOVERING;
            if (maze.active && recovering) {
                if (!ready || !stopped || (painted_sweep && !stationary_sweep)) {
                    turn.proof.consecutive = 0u;
                    turn.last_rear_tick = 0u;
                }
                if (!control.imu_ready) {
                    imu_rescan_pending = true;
                } else if (imu_rescan_pending) {
                    imu_rescan_pending = false;
                    AmrMazeBeginRescan(&maze);
                    settle_until = next_plan = now + AMR_REPLAN_SETTLE_MS;
                }
            }
            const bool scanned_after_stop = (int32_t)(scan.scan_tick - settle_until) >= 0 &&
                                            (int32_t)(status.scan_tick - settle_until) >= 0;
            const bool needs_maze_route = maze.active && running_sequence == 0u &&
                (status.state == leg || recovering) &&
                (status.reason == AMR_OK || status.reason == AMR_REPLANNING);
            const bool plan_due = (int32_t)(now - next_plan) >= 0;
            const bool rescan_ready = !recovering || (stationary_sweep && scanned_after_stop);
            if (needs_maze_route && ready && stopped && plan_due && rescan_ready) {
                const bool returning = leg == AMR_RETURN;
                next_wait_log = now + PLAN_WAIT_LOG_MS;
                if (AmrMazeAtGoal(&maze, returning)) {
                    record_plan_diagnostic(command_id, now, status.scans, AmrMazeSelectedEdge(&maze, &walls),
                                           "goal_reached");
                    if (returning) status.return_ms = now - stage_start;
                    else status.exit_ms = now - stage_start;
                    status.state = !returning && status.round_trip ? AMR_AT_EXIT : AMR_COMPLETE;
                    stage_start = now;
                } else if (!AmrMazeSelect(&maze, &walls, &start, returning)) {
                    record_plan_diagnostic(command_id, now, status.scans, AmrMazeSelectedEdge(&maze, &walls),
                                           explore_active ? "explore_done" : "no_branch");
                    if (explore_active) {
                        /* Nothing left to visit: the exploration is finished. */
                        status.state = AMR_COMPLETE;
                        stage_start = now;
                    } else {
                        status.reason = AMR_NO_ROUTE;
                    }
                } else {
                    const AmrMazeSelection selection = AmrMazeSelectedEdge(&maze, &walls);
                    const char *rejection = AmrMazePrepareRoute(&maze, &walls, &occupancy, &start, returning,
                                                                &straight, &route.path);
                    if (rejection == NULL) rejection = route_start_rejection(&scan, &start, &route.path);
                    const bool spin_blocked = recovering && rejection != NULL &&
                        strcmp(rejection, "start_turn_clearance") == 0;
                    const bool at_exit = returning && selection.current == maze.goal &&
                                         maze.step == AMR_MAZE_PARENT;
                    const bool exit_blocked = spin_blocked && at_exit;
                    bool back_up = false;
                    if (spin_blocked) {
                        turn.corrected = false;
                        if (AmrPlanRecheckTurn(&occupancy,&start,now,&turn.proof)) {
                            turn.corrected = true;
                            rejection = "turn_map_rechecked";
                            turn.last_rear_tick = 0u;
                        } else if (!at_exit && turn.attempts + 1u >= TURN_TRY_RETREAT && !turn.used) {
                            const char *why = AmrMazeTurnRetreat(&maze,&walls,&occupancy,&start,&odom_at_plan,
                                                                  &approach,&scan,now,&route.path);
                            if (why) {
                                turn.last_rear_tick = 0u;
                                rejection = why;
                            } else {
                                back_up = turn.last_rear_tick && scan.scan_tick != turn.last_rear_tick &&
                                          scan.scan_tick - turn.last_rear_tick <= 200u;
                                turn.last_rear_tick = scan.scan_tick;
                                rejection = "turn_verify_retreat";
                            }
                        } else if (turn.used) rejection = "turn_retreat_spent";
                    } else {
                        turn.proof.consecutive = 0u;
                        turn.last_rear_tick = 0u;
                        if (!rejection && turn.corrected &&
                            !AmrPlanProofStillClear(&occupancy,&start,now,&turn.proof)) {
                            rejection = "turn_lidar_unverified";
                        }
                    }
                    if (!exit_blocked) retreat_scans = 0u;
                    const bool clear = rejection == NULL;
                    /* Count refusals on this step even if a new obstacle
                     * changes the reason from pivot to corridor clearance. */
                    if (recovering && !clear) ++turn.attempts;
                    const AmrMazeRecovery recovery = recovering ?
                        AmrMazeRescan(&maze, &walls, &occupancy, &start, clear) :
                        (clear ? AMR_MAZE_RETRY : AMR_MAZE_WAIT);
                    if (turn.attempts >= TURN_WAIT_LIMIT && !clear && recovery == AMR_MAZE_WAIT) {
                        status.reason = AMR_RECOVERY_BLOCKED;
                        rejection = spin_blocked || turn.corrected ? "turn_recovery_limit" : "route_recovery_limit";
                    } else if (back_up && recovery == AMR_MAZE_WAIT) {
                        turn.backing = turn.used = true;
                        running_sequence = queue_retreat(&route,&odom_at_plan,&start);
                        rejection = "turn_retreat_queued";
                    } else if (exit_blocked && !turn.corrected) {
                        rejection = AmrMazeExitRetreat(&maze, &walls, &occupancy, &start, &odom_at_plan,
                                                       &approach, &scan, now, retreats);
                        if (rejection != NULL) {
                            retreat_scans = 0u;
                        } else if (++retreat_scans < 2u) {
                            rejection = "exit_verify_retreat";
                        } else {
                            ++retreats;
                            retreat_scans = 0u;
                            running_sequence = queue_retreat(&route,&odom_at_plan,&start);
                            rejection = "exit_retreat_queued";
                        }
                    } else if (recovery == AMR_MAZE_RETRY) {
                        status.state = leg;
                        status.reason = AMR_OK;
                        status.route = AMR_PLAN_GOAL;
                        route.command.a = (int16_t)lroundf(1000.0f * target.x_m);
                        route.command.b = (int16_t)lroundf(1000.0f * target.y_m);
                        route.verified_turn = turn.corrected;
                        running_sequence = queue_path(&route, 'P');
                        rejection = turn.corrected ? "turn_verified_queued" :
                                    maze.reserved ? "paired_route_queued" : "route_queued";
                    } else if (recovery == AMR_MAZE_ABANDON || recovery == AMR_MAZE_SKIP_BLOCKED) {
                        rejection = recovery == AMR_MAZE_ABANDON ? "wall_confirmed" : "edge_blocked_after_rescan";
                        AmrMazeAbandon(&maze, &start);
                        turn = (TurnRecovery){0};
                        status.state = leg;
                        status.reason = AMR_OK;
                        next_plan = now;
                    } else if (!recovering) {
                        AmrMazeBeginRescan(&maze);
                        status.state = AMR_RECOVERING;
                        status.reason = AMR_REPLANNING;
                        settle_until = now;
                    }
                    record_plan_diagnostic(command_id, now, status.scans, selection,
                                           rejection != NULL ? rejection : "wait_clear_rescan");
                }
            } else if (needs_maze_route && (int32_t)(now - next_wait_log) >= 0) {
                const char *reason = !control.imu_ready ? "wait_imu" :
                    !lidar_receiving || !NavLidarFresh(&scan, now) ? "wait_lidar" :
                    !ready ? "wait_map" : !stopped ? "wait_stop" :
                    !plan_due ? "wait_settle" : "wait_stationary_scan";
                record_plan_diagnostic(command_id, now, status.scans, AmrMazeSelectedEdge(&maze, &walls), reason);
                next_wait_log = now + PLAN_WAIT_LOG_MS;
            }
            if (!maze.active && (status.reason == AMR_OK || status.reason == AMR_REPLANNING) &&
                status.state != AMR_AT_EXIT && status.state != AMR_COMPLETE && running_sequence == 0u &&
                ready && stopped && (!recovering || scanned_after_stop) && (int32_t)(now - next_plan) >= 0) {
                AmrPlanResult plan = AMR_PLAN_NONE;
                if (suspended_plan != AMR_PLAN_NONE &&
                    AmrPlanPathClear(&occupancy, &start, &route.path, 0u) &&
                    route_start_rejection(&scan, &start, &route.path) == NULL) {
                    plan = suspended_plan;
                }
                suspended_plan = AMR_PLAN_NONE;
                if (plan == AMR_PLAN_NONE) {
                    prefix_only = false;
                    plan = plan_mission_route(&start, target, leg, frontiers, frontier_count,
                                              blocked, blocked_count, &route.path);
                }
                /* An obstacle may have moved. Reconsider avoided edges using the live guard. */
                if (plan == AMR_PLAN_NONE && blocked_count != 0u &&
                    (!recovering || now - replan_since >= AMR_REPLAN_RELAX_MS)) {
                    plan = plan_mission_route(&start, target, leg, frontiers, frontier_count,
                                              NULL, 0u, &route.path);
                }
                if (plan != AMR_PLAN_NONE && route_start_rejection(&scan, &start, &route.path) == NULL) {
                    status.state = leg;
                    status.reason = AMR_OK;
                    status.route = plan;
                    route.command.a = (int16_t)lroundf(1000.0f * target.x_m);
                    route.command.b = (int16_t)lroundf(1000.0f * target.y_m);
                    running_sequence = queue_path(&route, 'P');
                } else if (plan != AMR_PLAN_NONE) {
                    remember_blocked_step(blocked, &blocked_count, &start, &route.path, 0u);
                    if (!recovering) {
                        replan_since = now;
                        settle_until = now + AMR_REPLAN_SETTLE_MS;
                    }
                    status.state = AMR_RECOVERING;
                    status.reason = AMR_REPLANNING;
                    next_plan = now + AMR_PLAN_INTERVAL_MS;
                } else {
                    /* No route yet. Try again; do not end the mission. */
                    next_plan = now + AMR_PLAN_INTERVAL_MS;
                }
            }
            if (status.reason != AMR_OK && status.reason != AMR_REPLANNING) {
                status.state = AMR_FAILED;
                status.route = AMR_PLAN_NONE;
                route.fault = status.reason == AMR_TIME_LIMIT ? FAULT_TIMEOUT : FAULT_NONE;
                (void)queue_path(&route, 'E');
            }
        }

        uint8_t row[AMR_MAP_SIZE];
        if (row_consumed && status.scans != 0u) {
            for (int x = 0; x < AMR_MAP_SIZE; ++x) row[x] = (uint8_t)AmrMapCell(&occupancy, x, next_row);
        }
        taskENTER_CRITICAL();
        amr_status = status;
        if (row_consumed && status.scans != 0u) {
            memcpy(grid_row, row, sizeof grid_row);
            grid_row_number = next_row;
            next_row = (uint8_t)((next_row + 1u) % AMR_MAP_SIZE);
            ++grid_version;
        }
        taskEXIT_CRITICAL();
        timing_end(TIME_PLAN, started);
    }
}

static float limit_magnitude(float value, float bound)
{
    return fminf(bound, fmaxf(-bound, value));
}

static uint16_t read_pot(uint8_t channel);

static bool read_operator_controls(uint32_t tick, bool moving)
{
    static bool armed, consumed, b1_raw, b1_stable;
    static uint8_t b1_count, pot_count;
    static uint32_t b1_since;
    const bool pressed = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET;
    if (pressed != b1_raw) {
        b1_raw = pressed;
        b1_count = 0u;
    } else if (b1_count < 3u && ++b1_count == 3u) {
        if (!pressed && !armed) {
            armed = true;
        } else if (armed && pressed && !b1_stable) {
            b1_since = tick;
            consumed = moving;
            if (consumed) submit_command((Cmd_t){ .kind = 'S' });
        } else if (armed && !pressed && b1_stable && !consumed) {
            const uint32_t held = tick - b1_since;
            submit_command((Cmd_t){ .kind = held >= 2200u ? 'M' : (held >= 800u ? 'H' : 'A') });
        }
        b1_stable = pressed;
    }

    bool adc_stop = false;
#if AMR_ADC_KEYS
    static const int levels[] = {AMR_ADC_KEY_START, AMR_ADC_KEY_HOME, AMR_ADC_KEY_STOP, AMR_ADC_KEY_MODE};
    static const char commands[] = {'A', 'H', 'S', 'M'};
    static char last, sent;
    static uint8_t stable;
    const uint16_t raw = adc_read(13u);
    char key = 0;
    for (unsigned i = 0u; i < sizeof commands; ++i) {
        if ((unsigned)abs((int)raw - levels[i]) <= AMR_ADC_KEY_WINDOW) key = commands[i];
    }
    adc_stop = key == 'S' || raw > 4095u;
    if (key != last) {
        stable = 0u;
        last = key;
    } else if (stable < 2u && ++stable == 2u && sent != key) {
        sent = key;
        if (key != 0) submit_command((Cmd_t){ .kind = key });
    }
#endif

    if (++pot_count >= 5u) {
        pot_count = 0u;
        s_mv1 = read_pot(10u);
        s_mv2 = read_pot(11u);
        s_mv3 = read_pot(12u);
    }
    return pressed || adc_stop;
}

static void Task_Ctrl(void *arg)
{
    (void)arg;
    uint32_t tick = osKernelGetTickCount();
    uint32_t previous = microseconds() - 10000u;
    uint32_t started = 0u, selected = 0u;
    unsigned heartbeat = 0u;
    int16_t last_l = left_encoder_count(), last_r = right_encoder_count();
    NavPose estimate = { .yaw_rad = NAV_INITIAL_YAW_RAD };
    NavTracker tracker;
    NavPid l_pid, r_pid;
    NavResetTracker(&tracker);
    NavResetPid(&l_pid);
    NavResetPid(&r_pid);
    PathMessage active = {0};
    PathMessage next;
    NavReport report = {0};
    float manual_done = 0.0f;
    bool had_imu = false;
    bool was_driving = false, braking = false;
    uint32_t brake_started = 0u;
#if AMR_ENABLE_ENCODER_STALL_STOP
    uint32_t left_motion = microseconds(), right_motion = left_motion;
#endif

    for (;;) {
        wait_period(&tick, 10u);
        const uint32_t now = timing_begin(TIME_POSE);
        const int16_t applied_l = report.pwm_l, applied_r = report.pwm_r;
        taskENTER_CRITICAL();
        const AmrStatus mission = amr_status;
        taskEXIT_CRITICAL();
        const bool operator_stop = read_operator_controls(osKernelGetTickCount(),
            report.state == NAV_RUNNING || report.state == NAV_IMU_WAIT || mission_active(mission.state));
        const float dt = (float)(now - previous) * 1.0e-6f;
        previous = now;
        const int16_t now_l = left_encoder_count(), now_r = right_encoder_count();
        const float dl = (float)(int16_t)(now_l - last_l) * MM_PER_TICK_L * PART2_ENCODER_L * 0.001f;
        const float dr = (float)(int16_t)(now_r - last_r) * MM_PER_TICK_R * PART2_ENCODER_R * 0.001f;
        last_l = now_l;
        last_r = now_r;
        taskENTER_CRITICAL();
        const float yaw = imu_yaw;
        const float bias = imu_bias_dps;
        const bool imu_fresh = ImuSampleReady(&imu_samples, microseconds());
        const bool imu_ready = imu_calibrated && imu_fresh;
        const uint8_t imu_state = !imu_fresh ? IMU_WAIT_LINK : (imu_ready ? IMU_READY : IMU_CALIBRATING);
        const uint32_t latest = newest_command;
        const NavTransform correction = map_transform;
        taskEXIT_CRITICAL();
        const float track = TRACK_MM * 0.001f;
        const bool valid_dt = dt >= 0.001f && dt <= 0.04f;
        const float actual_l = valid_dt ? dl / dt : 0.0f;
        const float actual_r = valid_dt ? dr / dt : 0.0f;
        const bool pose_ok = NavUpdatePose(&estimate, dl, dr, track, yaw, imu_ready);
        const NavPose world = NavMapPose(estimate, correction);
        taskENTER_CRITICAL();
        raw_pose = estimate;
        odom_x = world.x_m * 1000.0f;
        odom_y = world.y_m * 1000.0f;
        odom_th_deg = world.yaw_rad * 57.2957795f;
        taskEXIT_CRITICAL();
        timing_end(TIME_POSE, now);

        const uint32_t track_start = timing_begin(TIME_TRACK);
        if (selected != latest) {
            selected = latest;
            active.path.count = 0u;
            active.command.kind = 0;
            report = (NavReport){ .command.id = latest, .state = NAV_IDLE };
            NavResetPid(&l_pid);
            NavResetPid(&r_pid);
        }
        while (osMessageQueueGet(Q_Path, &next, NULL, 0u) == osOK) {
            if (next.command.id != selected) continue;
            if (next.trims_sequence != 0u) {
                if (next.trims_sequence != active.sequence) continue;
                active = next;
                report.path_sequence = next.sequence;
                report.count = (uint8_t)next.path.count;
                if (report.index > report.count) report.index = report.count;
                if (report.state == NAV_RUNNING && tracker.waypoint_index >= next.path.count) {
                    report.state = NAV_DONE;
                }
                taskENTER_CRITICAL();
                published_path = next;
                taskEXIT_CRITICAL();
                continue;
            }
            active = next;
            const NavReport previous_report = report;
            report = (NavReport){ .command = next.command, .path_sequence = next.sequence,
                                  .count = (uint8_t)next.path.count };
            if (next.command.kind == 'S') {
                report.state = NAV_STOPPED;
            } else if (next.command.kind == 'I') {
                report.state = NAV_IDLE;
                report.count = 0u;
            } else if (next.command.kind == 'E') {
                if (next.fault != FAULT_NONE) {
                    report.state = NAV_FAULT;
                    report.fault = next.fault;
                } else {
                    report.state = previous_report.state == NAV_LIDAR_STOP ? NAV_LIDAR_STOP : NAV_FAULT;
                    report.fault = previous_report.fault ? previous_report.fault : FAULT_PATH;
                    report.obstacle_stop = previous_report.obstacle_stop;
                }
                report.count = 0u;
            } else {
                report.state = PART2_ENABLE_MOTORS ? NAV_RUNNING : NAV_BENCH;
            }
            started = now;
#if AMR_ENABLE_ENCODER_STALL_STOP
            left_motion = right_motion = now;
#endif
            had_imu = false;
            manual_done = 0.0f;
            NavResetTracker(&tracker);
            taskENTER_CRITICAL();
            published_path = next;
            taskEXIT_CRITICAL();
        }
        const bool retreating = active.command.kind == PATH_EXIT_RETREAT;
        const bool autonomous = active.command.kind == 'P' || retreating;
        float left = 0.0f, right = 0.0f;
        if (report.state == NAV_RUNNING || report.state == NAV_IMU_WAIT) {
            if (!pose_ok || dt > 0.04f || dt < 0.001f) {
                report.state = NAV_FAULT;
                report.fault = FAULT_CONTROL;
            } else if ((retreating && now - started >= AMR_REVERSE_TIMEOUT_US) ||
                       (!autonomous && now - started > 45000000u)) {
                report.state = NAV_FAULT;
                report.fault = FAULT_TIMEOUT;
            } else if (!imu_ready) {
                const bool lost_imu = had_imu || autonomous;
                report.state = lost_imu ? NAV_FAULT : NAV_IMU_WAIT;
                report.fault = lost_imu ? FAULT_IMU : FAULT_NONE;
            } else {
                if (!had_imu) {
#if AMR_ENABLE_ENCODER_STALL_STOP
                    left_motion = right_motion = now;
#endif
                    started = now;
                    had_imu = true;
                }
                report.state = NAV_RUNNING;
                if (retreating) {
                    /* Rear observation is mandatory even when general near-stop is off. */
                    taskENTER_CRITICAL();
                    const NavLidarStatus rear = lidar_status;
                    taskEXIT_CRITICAL();
                    if (!lidar_receiving || !NavReverseObserved(&rear, osKernelGetTickCount())) {
                        report.state = NAV_LIDAR_STOP;
                        report.obstacle_stop = rear.reverse_obstacle;
                        report.fault = rear.reverse_obstacle.distance_mm ? FAULT_OBSTACLE : FAULT_LIDAR_BLIND;
                    } else {
                        const NavTrackStatus result = NavReverseStep(&active.reverse_origin, &estimate, &left, &right);
                        if (result == NAV_TRACK_ARRIVED) {
                            report.state = NAV_DONE;
                            report.index = 1u;
                        } else if (result != NAV_TRACK_RUNNING) {
                            report.state = NAV_FAULT;
                            report.fault = FAULT_CONTROL;
                        }
                    }
                } else if (autonomous) {
                    NavSpeedLimits limits = NavSpeedFromPots(s_mv1, s_mv2);
                    if (active.verified_turn) limits.pivot_deg_s = AMR_AUTO_MIN_DEG_S;
                    const NavTrackStatus result = NavTrackDrive(&tracker, &active.path, &world,
                                                                track, dt, &limits, &left, &right);
                    report.index = (uint8_t)tracker.waypoint_index;
                    report.state = result == NAV_TRACK_RUNNING ? NAV_RUNNING :
                                   (result == NAV_TRACK_ARRIVED ? NAV_DONE : NAV_FAULT);
                    if (result == NAV_TRACK_INVALID) report.fault = FAULT_CONTROL;
                } else {
                    const char kind = active.command.kind;
                    const bool linear = kind == 'F' || kind == 'B';
                    const float signed_target = (float)active.command.a * ((kind == 'B' || kind == 'R') ? -1.0f : 1.0f);
                    manual_done += linear ? (dl + dr) * 500.0f : (dr - dl) * 57.2957795f / track;
                    const float error = signed_target - manual_done;
                    if (fabsf(error) < (linear ? 3.0f : 2.0f)) {
                        report.state = NAV_DONE;
                    } else if (linear) {
                        const float cap = V_MIN_MMS + (float)s_mv1 * (V_MAX_MMS - V_MIN_MMS) / 3300.0f;
                        left = right = limit_magnitude(0.0015f * error, 0.001f * cap);
                    } else {
                        const float cap = W_MIN_DPS + (float)s_mv2 * (W_MAX_DPS - W_MIN_DPS) / 3300.0f;
                        right = limit_magnitude(3.0f * error, cap) * track * 0.00872664626f;
                        left = -right;
                    }
                }
            }
        }
        if (PART2_ENABLE_MOTORS && report.state == NAV_RUNNING) {
            report.motion = (uint8_t)NavDriveMotion(left, right);
#if AMR_ENABLE_LIDAR_ESTOP
            taskENTER_CRITICAL();
            const NavLidarStatus scan = lidar_status;
            taskEXIT_CRITICAL();
            /* Stop now. Only the mission planner can issue a new autonomous path. */
            NavLidarHit obstacle = NavLidarHazard(&scan, (NavMotion)report.motion);
            const NavMotion motion_measured = NavDriveMotion(actual_l, actual_r);
            const NavLidarHit moving_obstacle = NavLidarHazard(&scan, motion_measured);
            if (moving_obstacle.distance_mm != 0u &&
                (obstacle.distance_mm == 0u || moving_obstacle.distance_mm < obstacle.distance_mm)) {
                obstacle = moving_obstacle;
            }
            const uint32_t scan_now = osKernelGetTickCount();
            if (!lidar_receiving || !NavLidarFresh(&scan, scan_now)) {
                report.state = NAV_LIDAR_STOP;
                report.fault = FAULT_LIDAR_STALE;
            } else if (obstacle.distance_mm != 0u) {
                report.state = NAV_LIDAR_STOP;
                report.fault = FAULT_OBSTACLE;
                report.obstacle_stop = obstacle;
            } else if (!NavLidarDirectionObserved(&scan, (NavMotion)report.motion) ||
                       !NavLidarDirectionObserved(&scan, motion_measured)) {
                report.state = NAV_LIDAR_STOP;
                report.fault = FAULT_LIDAR_BLIND;
            }
#endif
        }
        if (PART2_ENABLE_MOTORS && report.state == NAV_RUNNING) {
            const float fastest = fmaxf(fabsf(left), fabsf(right));
            const float speed_cap = 0.10f + (AMR_WHEEL_LIMIT_MPS - 0.10f) * s_mv1 / 3300.0f;
            if (!autonomous && fastest > speed_cap) {
                const float scale = speed_cap / fastest;
                left *= scale;
                right *= scale;
            }
#if AMR_ENABLE_ENCODER_STALL_STOP
            if (dl != 0.0f || fabsf(left) < 0.040f) left_motion = now;
            if (dr != 0.0f || fabsf(right) < 0.040f) right_motion = now;
            const bool left_stalled = now - left_motion > 800000u;
            const bool right_stalled = now - right_motion > 800000u;
            if (left_stalled || right_stalled) {
                report.state = NAV_FAULT;
                report.fault = left_stalled ?
                    (right_stalled ? FAULT_STALL_BOTH : FAULT_STALL_LEFT) : FAULT_STALL_RIGHT;
            }
#endif
        }
        timing_end(TIME_TRACK, track_start);

        const uint32_t motor_start = timing_begin(TIME_MOTOR);
        report.imu_ready = imu_ready;
        report.imu_state = imu_state;
        report.ticks_l = now_l;
        report.ticks_r = now_r;
        report.pwm_l = 0;
        report.pwm_r = 0;
        const float u_l = report.state == NAV_RUNNING ?
                          NavMotorStep(&l_pid, left, actual_l, dt, applied_l * 0.001f) : 0.0f;
        const float u_r = report.state == NAV_RUNNING ?
                          NavMotorStep(&r_pid, right, actual_r, dt, applied_r * 0.001f) : 0.0f;
        taskENTER_CRITICAL();
        const bool driving = report.state == NAV_RUNNING && newest_command == selected && !operator_stop;
        if (!driving) {
            if (was_driving) {
                braking = true;
                brake_started = motor_start;
            }
            was_driving = false;
            braking = braking && motor_start - brake_started < 250000u;
            if (braking) motor_brake();
            else motor_set(0, 0);
            NavResetPid(&l_pid);
            NavResetPid(&r_pid);
        } else {
            braking = false;
            report.pwm_l = (int16_t)(1000.0f * u_l);
            report.pwm_r = (int16_t)(1000.0f * u_r);
            motor_set(report.pwm_l, report.pwm_r);
            was_driving |= report.pwm_l != 0 || report.pwm_r != 0;
        }
        control_report = (ControlReport){
            .run = report.command.id,
            .reference_l = driving ? (int16_t)(1000.0f * left) : 0,
            .reference_r = driving ? (int16_t)(1000.0f * right) : 0,
            .actual_l = (int16_t)limit_magnitude(1000.0f * actual_l, 32000.0f),
            .actual_r = (int16_t)limit_magnitude(1000.0f * actual_r, 32000.0f),
            .gyro_yaw10 = (int16_t)(572.957795f * yaw),
            .fused_yaw10 = (int16_t)(572.957795f * world.yaw_rad),
            .bias_mdps = (int16_t)(1000.0f * bias),
            .braking = braking,
        };
        nav_report = report;
        taskEXIT_CRITICAL();
        timing_end(TIME_MOTOR, motor_start);
        if (++heartbeat >= 50u) {
            heartbeat = 0u;
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        }
    }
}

static uint16_t read_pot(uint8_t channel)
{
    const uint16_t value = adc_read(channel);
    return value <= 4095u ? (uint16_t)(((uint32_t)value * 3300u) / 4095u) : 0u;
}

/* ======================================================= OLED module key K2 ==*/
/* Restored 2026-12-11: K2 is wired to PB0 on the OLED carrier and pulls the pad
 * high while it is pressed (the pad idles low). The idle level is learnt at boot
 * so either polarity works, and one press starts the free exploration. */
#define AMR_KEY2_PORT GPIOB
#define AMR_KEY2_PIN  GPIO_PIN_0

static int8_t key2_idle = -1;
static volatile uint32_t key2_presses;

static void key2_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin  = AMR_KEY2_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(AMR_KEY2_PORT, &g);

    key2_idle = HAL_GPIO_ReadPin(AMR_KEY2_PORT, AMR_KEY2_PIN) == GPIO_PIN_SET ? 1 : 0;
    key2_log("idle", key2_idle);
}

/* Two samples at the opposite level fire once; the key must be released (and the
 * next press counted from scratch) before it can fire again. */
static void key2_poll(void)
{
    static uint8_t count;
    static bool armed = true;
    const int level = HAL_GPIO_ReadPin(AMR_KEY2_PORT, AMR_KEY2_PIN) == GPIO_PIN_SET ? 1 : 0;

    if (key2_idle < 0 || level == key2_idle) {
        count = 0u;
        armed = true;
        return;
    }
    if (!armed || ++count < 2u) return;
    count = 0u;
    armed = false;
    key2_presses++;
    key2_log("stop", level);
    submit_command((Cmd_t){ .kind = 'S' });           /* emergency stop */
}

/* Reports the first pad that moved on the telemetry link too; the OLED bottom
 * line carries the same answer for when the link is not being watched. */
static void key2_log(const char *what, int level)
{
    char buf[32];
    const int n = snprintf(buf, sizeof buf, "[K2] %s=%d\r\n", what, level);
    if (n > 0 && (size_t)n < sizeof buf) uart4_tx_bytes((const uint8_t *)buf, (uint16_t)n);
}

static void Task_UI(void *arg)
{
    (void)arg;
    uint32_t time = osKernelGetTickCount();
    uint8_t row = 0u;
    for (;;) {
        wait_period(&time, 50u);
        const uint32_t start = timing_begin(TIME_OLED);
        char line[32];
        if (AMR_ENABLE_OLED) key2_poll();
        taskENTER_CRITICAL();
        const NavReport status = nav_report;
        const AmrStatus mission = amr_status;
        const int x = (int)odom_x, y = (int)odom_y, yaw = (int)odom_th_deg;
        taskEXIT_CRITICAL();
        switch (row) {
            case 0: snprintf(line, sizeof line, "K%u %s %s%s", (unsigned)key2_presses,
                             PART2_ENABLE_MOTORS ? "DRV" : "BENCH",
                             mission.round_trip ? "2WAY" : "1WAY", explore_active ? " EXP" : ""); break;
            case 1: snprintf(line, sizeof line, "X %d Y %d", x, y); break;
            case 2: snprintf(line, sizeof line, "YAW %d", yaw); break;
            case 3: snprintf(line, sizeof line, "EXIT %d %d", mission.exit_x_mm, mission.exit_y_mm); break;
            case 4:
                if (mission.state == AMR_RECOVERING) {
                    snprintf(line, sizeof line, "REPLANNING");
                } else if (status.state == NAV_LIDAR_STOP) {
                    snprintf(line, sizeof line, "%s", status.fault == FAULT_OBSTACLE ?
                             "OBSTACLE STOP" : status.fault == FAULT_LIDAR_BLIND ?
                             "NO ECHO STOP" : "LIDAR LOST STOP");
                } else {
                    static const char *const names[] = {"IDLE", "TO EXIT", "AT EXIT", "RETURN",
                                                       "COMPLETE", "STOPPED", "FAILED", "GOTO"};
                    snprintf(line, sizeof line, "%s E%u M%u", names[mission.state],
                             (unsigned)mission.reason, (unsigned)status.fault);
                }
                break;
            case 5: {
                static const char *const imu_names[] = {"LINK", "CAL", "OK"};
                snprintf(line, sizeof line, "IMU %s ICP %lu", imu_names[status.imu_state],
                         (unsigned long)mission.matches);
                break;
            }
            case 6: snprintf(line, sizeof line, "SCAN %lu WP %u/%u", (unsigned long)mission.scans,
                             (unsigned)status.index, (unsigned)status.count); break;
            default:
                if (mission.state == AMR_FAILED)
                    snprintf(line, sizeof line, "FAIL R%u", (unsigned)mission.reason);
                else
                    snprintf(line, sizeof line, "OUT %lus BACK %lus",
                             (unsigned long)(mission.exit_ms / 1000u),
                             (unsigned long)(mission.return_ms / 1000u));
                break;
        }
        oled_render_page(row, line);
        row = (uint8_t)((row + 1u) % AMR_OLED_PAGES);
        timing_end(TIME_OLED, start);
    }
}

static void transmit_line(const char *line, int length, size_t capacity)
{
    if (length > 0 && (size_t)length < capacity) uart4_tx_bytes((const uint8_t *)line, (uint16_t)length);
}

/* A keeps the drive panel alive. M is what unlocks the command buttons.
 * Both lead the burst so a BLE bridge that keeps only the head still
 * delivers them. C and O follow on the ticks that are not a full scan. */
static void transmit_drive_line(const NavReport *report)
{
    char line[96];
    int n = snprintf(line, sizeof line, "A %lu %u %u %u %d %d %d %d\r\n",
                     (unsigned long)report->command.id, (unsigned)PART2_ENABLE_MOTORS,
                     (unsigned)report->fault, (unsigned)report->imu_ready,
                     report->ticks_l, report->ticks_r, report->pwm_l, report->pwm_r);
    transmit_line(line, n, sizeof line);
}

static void transmit_motion_status(const NavReport *report, const ControlReport *control,
                                   const NavLidarStatus *scan)
{
    char line[96];
    int n = snprintf(line, sizeof line, "C %lu %d %d %d %d %d %d %d %u\r\n",
                 (unsigned long)control->run, control->reference_l, control->reference_r,
                 control->actual_l, control->actual_r, control->gyro_yaw10,
                 control->fused_yaw10, control->bias_mdps, (unsigned)control->braking);
    transmit_line(line, n, sizeof line);
    const bool fresh = lidar_receiving && NavLidarFresh(scan, osKernelGetTickCount());
    const NavMotion motion = (NavMotion)report->motion;
#if AMR_ENABLE_LIDAR_ESTOP
    const NavLidarHit obstacle = NavLidarHazard(scan, motion == NAV_MOTION_IDLE ? NAV_MOTION_FORWARD : motion);
    const unsigned blocked = fresh && obstacle.distance_mm != 0u;
#else
    const unsigned blocked = 0u;
#endif
    n = snprintf(line, sizeof line, "O %u %u %u %u %d %d %u %d\r\n", (unsigned)fresh,
                 blocked,
                 fresh ? (unsigned)scan->nearest.distance_mm : 0u,
                 (unsigned)report->obstacle_stop.distance_mm,
                 fresh && scan->nearest.distance_mm ? (int)scan->nearest.angle_q6 : -1,
                 report->obstacle_stop.distance_mm ? (int)report->obstacle_stop.angle_q6 : -1,
                 (unsigned)motion, (int)PART2_LIDAR_FRONT_Q6);
    transmit_line(line, n, sizeof line);
}

static void transmit_plan_diagnostic(void)
{
    taskENTER_CRITICAL();
    const bool pending = plan_log_read != plan_log_write;
    const PlanDiagnostic log = plan_log[plan_log_read];
    taskEXIT_CRITICAL();
    if (!pending) return;

    char line[80];
    const int n = snprintf(line, sizeof line, "K %lu %lu %lu %d %d %d %s\r\n",
                           (unsigned long)log.run, (unsigned long)log.board_ms, (unsigned long)log.scans,
                           log.selection.current, log.selection.next, log.selection.wall_confirmed, log.reason);
    if (n <= 0 || (size_t)n >= sizeof line || n > TX_CAPACITY - tx_size) return;
    transmit_line(line, n, sizeof line);
    taskENTER_CRITICAL();
    plan_log_read = (plan_log_read + 1u) % PLAN_DIAGNOSTIC_SLOTS;
    taskEXIT_CRITICAL();
}

static void Task_Tx(void *arg)
{
    (void)arg;
    static const char *const task_names[TIMING_COUNT] = {
        "imu", "lidar", "rx", "plan", "pose", "track", "motor", "oled", "tx" };
    uint32_t time = osKernelGetTickCount(), sequence = 0u, path_run = 0u;
    unsigned stat = 0u, cursor = 0u;
    for (;;) {
        wait_period(&time, 50u);
        const uint32_t start = timing_begin(TIME_TX);
        if (tx_size != 0u) {
            flush_telemetry();
            timing_end(TIME_TX, start);
            continue;
        }
        taskENTER_CRITICAL();
        const MazeOrigin origin = maze_origin;
        const bool same_path_origin = published_path.origin_revision == origin.revision;
        const NavReport report = same_path_origin ? nav_report : (NavReport){0};
        const ControlReport control = control_report;
        const AmrStatus mission = amr_status;
        const NavLidarStatus scan = lidar_status;
        const ImuSampleRun samples = imu_samples;
        const int x = (int)lroundf(odom_x), y = (int)lroundf(odom_y);
        const int heading = (int)lroundf(odom_th_deg * 10.0f);
        const uint32_t run = same_path_origin ? published_path.command.id : 0u;
        const uint32_t revision = same_path_origin ? published_path.sequence : 0u;
        taskEXIT_CRITICAL();
        const bool scan_tick = (sequence % 8u) == 7u;
        transmit_drive_line(&report);
        char line[180];
        int n;
        /* Lead a light burst so the BLE bridge forwards the diagnostics. */
        if (sequence % 10u == 3u && !scan_tick) {
            taskENTER_CRITICAL();
            const uint16_t pot1 = s_mv1, pot2 = s_mv2;
            const uint32_t fixes = pivot_fixes;
            const float yaw_sum = pivot_yaw_sum;
            taskEXIT_CRITICAL();
            const NavSpeedLimits caps = NavSpeedFromPots(pot1, pot2);
            n = snprintf(line, sizeof line, "Q %lu %u %u %u %u %lu %ld\r\n",
                         (unsigned long)osKernelGetTickCount(), (unsigned)pot1, (unsigned)pot2,
                         (unsigned)caps.straight_mm_s, (unsigned)caps.pivot_deg_s,
                         (unsigned long)fixes, lroundf(57295.7795f * yaw_sum));
            transmit_line(line, n, sizeof line);
        }
        if (sequence % 20u == 6u) {
            n = snprintf(line, sizeof line, "U %lu %lu %lu %u %u\r\n",
                         (unsigned long)osKernelGetTickCount(), (unsigned long)osThreadGetStackSpace(hTaskPlan),
                         (unsigned long)attrPlan.stack_size, boot_flags, previous_overflow);
            transmit_line(line, n, sizeof line);
        }
        if (sequence % 20u == 2u) {
            uint32_t imu_fail[AMR_I2C_RESULT_COUNT], oled_fail[AMR_I2C_RESULT_COUNT] = {0};
            taskENTER_CRITICAL();
            memcpy(imu_fail, imu_i2c_errors, sizeof imu_fail);
            if (AMR_ENABLE_OLED) memcpy(oled_fail, oled.errors, sizeof oled_fail);
            const unsigned paused = AMR_ENABLE_OLED && oled.paused;
            const uint32_t chunks = AMR_ENABLE_OLED ? oled.chunks_sent : 0u;
            const uint32_t max_gap = imu_sample_gap_max;
            const unsigned oled_enabled = AMR_ENABLE_OLED && !oled.writes_disabled;
            const unsigned oled_ready = AMR_ENABLE_OLED && oled_standby();
            const uint32_t switch_count = AMR_ENABLE_OLED ? oled.switch_count : 0u;
            const uint32_t switch_ms = AMR_ENABLE_OLED ? oled.switch_ms : 0u;
            const uint32_t switch_chunks = AMR_ENABLE_OLED ? oled.chunks_at_switch : 0u;
            taskEXIT_CRITICAL();
            n = snprintf(line, sizeof line, "F %lu %lu %lu %lu %lu %lu %lu %lu %u %lu %lu %lu %u %u %lu %lu %lu\r\n",
                         (unsigned long)imu_fail[AMR_I2C_NACK], (unsigned long)imu_fail[AMR_I2C_TIMEOUT],
                         (unsigned long)imu_fail[AMR_I2C_BUSY], (unsigned long)imu_fail[AMR_I2C_OTHER],
                         (unsigned long)oled_fail[AMR_I2C_NACK], (unsigned long)oled_fail[AMR_I2C_TIMEOUT],
                         (unsigned long)oled_fail[AMR_I2C_BUSY], (unsigned long)oled_fail[AMR_I2C_OTHER],
                         paused, (unsigned long)chunks, (unsigned long)max_gap,
                         (unsigned long)imu_bus_recoveries, oled_enabled, oled_ready,
                         (unsigned long)switch_count, (unsigned long)switch_ms, (unsigned long)switch_chunks);
            transmit_line(line, n, sizeof line);
        }
        /* Keep the existing mission and scan bursts intact. On light ticks,
         * put the record ahead of map rows so short BLE bursts retain it. */
        if (!scan_tick && sequence % 4u != 0u) transmit_plan_diagnostic();
        if (sequence % 4u == 0u) {
            char home[20] = "";
            transmit_motion_status(&report, &control, &scan);
            if (mission.home_set) snprintf(home, sizeof home, " %d %d", mission.home_x_mm, mission.home_y_mm);
            n = snprintf(line, sizeof line, "M %u %u %u %u %d %d %lu %lu %lu %lu %d %d %d%s\r\n",
                         (unsigned)mission.state, (unsigned)mission.reason, (unsigned)mission.round_trip,
                         (unsigned)mission.route, mission.exit_x_mm, mission.exit_y_mm,
                         (unsigned long)mission.exit_ms, (unsigned long)mission.return_ms,
                         (unsigned long)mission.scans, (unsigned long)mission.matches,
                         mission.shift_mm, mission.turn_mdeg, mission.residual_mm, home);
            transmit_line(line, n, sizeof line);
        }
        n = snprintf(line, sizeof line, "J %lu %d %d %d\r\n", (unsigned long)origin.revision,
                         origin.revision ? origin.x_cell : -1, origin.revision ? origin.y_cell : -1,
                         origin.revision ? origin.heading_deg : -1);
        transmit_line(line, n, sizeof line);
        n = snprintf(line, sizeof line, "P %d %d %d\r\n", x, y, heading);
        transmit_line(line, n, sizeof line);
        n = snprintf(line, sizeof line, "N %lu %u %d %d %u %u\r\n", (unsigned long)report.command.id,
                     (unsigned)report.state, report.command.a, report.command.b,
                     (unsigned)report.index, (unsigned)report.count);
        transmit_line(line, n, sizeof line);
        if (path_run != revision) {
            cursor = 0u;
            path_run = revision;
        }
        n = snprintf(line, sizeof line, "V %lu %lu\r\n", (unsigned long)run, (unsigned long)revision);
        transmit_line(line, n, sizeof line);
        for (unsigned i = 0u; i < 2u; ++i) {
            taskENTER_CRITICAL();
            const unsigned count = published_path.path.count;
            const bool available = same_path_origin && maze_origin.revision == origin.revision &&
                                   published_path.sequence == revision && cursor < count;
            const NavPoint point = available ? published_path.path.points[cursor] : (NavPoint){0};
            taskEXIT_CRITICAL();
            if (!available) break;
            n = snprintf(line, sizeof line, "W %lu %u %ld %ld\r\n", (unsigned long)run, cursor,
                         lroundf(point.x_m * 1000.0f), lroundf(point.y_m * 1000.0f));
            transmit_line(line, n, sizeof line);
            if (++cursor == count) { cursor = 0u; break; }
        }
        if ((sequence & 1u) == 0u) {
            taskENTER_CRITICAL();
            const TaskTiming entry = timings[stat];
            taskEXIT_CRITICAL();
            n = snprintf(line, sizeof line, "T %s %lu %lu %lu\r\n", task_names[stat],
                         (unsigned long)entry.count, (unsigned long)entry.period, (unsigned long)entry.max);
            transmit_line(line, n, sizeof line);
            stat = (stat + 1u) % TIMING_COUNT;
        }
        if (scan_tick) map_send_scan(origin.revision);
        if (!scan_tick) {
            taskENTER_CRITICAL();
            if (maze_origin.revision == origin.revision && grid_version != grid_consumed) {
                const uint8_t row_number = grid_row_number;
                uint8_t cells[AMR_MAP_SIZE];
                memcpy(cells, grid_row, sizeof cells);
                grid_consumed = grid_version;
                taskEXIT_CRITICAL();
                n = snprintf(line, sizeof line, "G %u %ld %ld %u ", (unsigned)AMR_MAP_SIZE,
                             lroundf(1000.0f * AMR_MAP_ORIGIN_M),
                             lroundf(1000.0f * AMR_CELL_M), (unsigned)row_number);
                if (n > 0 && (size_t)n + AMR_MAP_SIZE + 2u < sizeof line) {
                    for (unsigned i = 0u; i < AMR_MAP_SIZE; ++i) line[n++] = (char)('0' + cells[i]);
                    line[n++] = '\r';
                    line[n++] = '\n';
                    transmit_line(line, n, sizeof line);
                }
            } else taskEXIT_CRITICAL();
        }
        if (sequence % 20u == 0u) {
            n = snprintf(line, sizeof line, "H %d %d %d %u %d %d %u %d %d\r\n",
                         AMR_BODY_FORWARD_MM, AMR_BODY_REAR_MM, AMR_BODY_HALF_WIDTH_MM,
                         NavBodyClearanceRadiusMm(), AMR_LIDAR_FORWARD_MM, AMR_LIDAR_RIGHT_MM,
                         (unsigned)AMR_LIDAR_NEAR_STOP_MM, AMR_LIDAR_CORRIDOR_LENGTH_MM,
                         AMR_LIDAR_CORRIDOR_HALF_WIDTH_MM);
            transmit_line(line, n, sizeof line);
            const long imu_age_ms = samples.consecutive ? (long)((microseconds() - samples.sample_us) / 1000u) : -1L;
            n = snprintf(line, sizeof line, "I %u %ld %lu %lu %lu\r\n", (unsigned)report.imu_state,
                         imu_age_ms, (unsigned long)imu_errors, 0ul,
                         (unsigned long)imu_bus_recoveries);
            transmit_line(line, n, sizeof line);
            n = snprintf(line, sizeof line, "RT ax=%d ay=%d az=%d gz=%d eL=%d eR=%d oX=%d oY=%d oT=%d o1=%u o2=%u o3=%u im=%lu cal=%u lk=%u pk=%lu\r\n",
                         (int)s_ax, (int)s_ay, (int)s_az, (int)s_gz,
                         PART2_ENCODER_L * left_encoder_count(), PART2_ENCODER_R * right_encoder_count(),
                         x, y, heading / 10, (unsigned)s_mv1, (unsigned)s_mv2, (unsigned)s_mv3,
                         (unsigned long)s_imu_frames, (unsigned)imu_calibrated,
                         (unsigned)map_lock, (unsigned long)s_map_pkts);
            transmit_line(line, n, sizeof line);
            n = snprintf(line, sizeof line, "D %lu %lu %lu %lu %lu %lu %lu\r\n",
                         (unsigned long)lidar_drop, (unsigned long)cmd_drop, (unsigned long)path_drop,
                         (unsigned long)imu_sem_full, (unsigned long)imu_errors,
                         0ul, (unsigned long)rx_drop);
            transmit_line(line, n, sizeof line);
        }
        flush_telemetry();
        ++sequence;
        timing_end(TIME_TX, start);
    }
}

/* 右轮编码器：TIM3，PA6=CH1 / PA7=CH2（AF2），四倍频计数。
   D157B 的 E1A/E1B 是开漏输出，所以这里开内部上拉。 */
static void init_right_encoder(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    g.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &g);

    TIM3->CR1   = 0;
    TIM3->PSC   = 0;
    TIM3->ARR   = 0xFFFFu;
    TIM3->CCMR1 = (1u << 0) | (1u << 8);        /* CC1S=01(TI1) CC2S=01(TI2) */
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3->SMCR  = (TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1); /* SMS=011 -> 四倍频 */
    TIM3->CNT   = 0;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CR1  |= TIM_CR1_CEN;
}

static int16_t right_encoder_count(void)
{
    return (int16_t)TIM3->CNT;
}

/* 左轮编码器：TIM8 CH1=PC6 / CH2=PC7（AF3），四倍频。 */
static void init_left_encoder(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();

    g.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF3_TIM8;
    HAL_GPIO_Init(GPIOC, &g);

    TIM8->CR1   = 0;
    TIM8->PSC   = 0;
    TIM8->ARR   = 0xFFFFu;
    TIM8->CCMR1 = (1u << 0) | (1u << 8);
    TIM8->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM8->SMCR  = (TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1);
    TIM8->CNT   = 0;
    TIM8->EGR   = TIM_EGR_UG;
    TIM8->CR1  |= TIM_CR1_CEN;
}

static int16_t left_encoder_count(void)
{
    return (int16_t)TIM8->CNT;
}

/* 电机：D157B 逻辑输入 AIN1/AIN2（右）、BIN1/BIN2（左）。
   AIN1=PB6 (TIM4_CH1)  AIN2=PB7 (TIM4_CH2)
   BIN1=PB14(TIM12_CH1) BIN2=PB15(TIM12_CH2)
   两路都是 20 kHz PWM（84 MHz / 4200）。
   两个输入都为 0 时滑行，都为高电平时制动。 */
static void motor_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM12_CLK_ENABLE();

    g.Pin       = GPIO_PIN_6 | GPIO_PIN_7;      /* AIN1 / AIN2 */
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin       = GPIO_PIN_14 | GPIO_PIN_15;    /* BIN1 / BIN2 */
    g.Alternate = GPIO_AF9_TIM12;
    HAL_GPIO_Init(GPIOB, &g);

    /* PWM mode 1 在 CH1/CH2：OCxM = 110 */
    TIM4->PSC   = 0u;
    TIM4->ARR   = 4199u;                        /* 84 MHz / 4200 = 20 kHz */
    TIM4->CCMR1 = (6u << 4) | (6u << 12);
    TIM4->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM4->CCR1  = 0u;
    TIM4->CCR2  = 0u;
    TIM4->CR1   = TIM_CR1_ARPE;
    TIM4->EGR   = TIM_EGR_UG;
    TIM4->CR1  |= TIM_CR1_CEN;

    TIM12->PSC   = 0u;
    TIM12->ARR   = 4199u;
    TIM12->CCMR1 = (6u << 4) | (6u << 12);
    TIM12->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM12->CCR1  = 0u;
    TIM12->CCR2  = 0u;
    TIM12->CR1   = TIM_CR1_ARPE;
    TIM12->EGR   = TIM_EGR_UG;
    TIM12->CR1  |= TIM_CR1_CEN;
}

/* Wheel commands use the LiDAR end as forward. TIM4 drives the right wheel
 * and TIM12 drives the left wheel through the existing harness. */
static void motor_set(int16_t l, int16_t r)
{
    if (l >  1000) l =  1000;
    if (l < -1000) l = -1000;
    if (r >  1000) r =  1000;
    if (r < -1000) r = -1000;

#if !PART2_ENABLE_MOTORS
    l = 0;
    r = 0;
#endif
    const int16_t channel_a = (int16_t)(PART2_MOTOR_R * r);
    const int16_t channel_b = (int16_t)(PART2_MOTOR_L * l);

    if (channel_a >= 0) {
        TIM4->CCR1 = (uint32_t)channel_a * 4199u / 1000u;
        TIM4->CCR2 = 0u;
    } else {
        TIM4->CCR1 = 0u;
        TIM4->CCR2 = (uint32_t)(-channel_a) * 4199u / 1000u;
    }

    if (channel_b >= 0) {
        TIM12->CCR1 = (uint32_t)channel_b * 4199u / 1000u;
        TIM12->CCR2 = 0u;
    } else {
        TIM12->CCR1 = 0u;
        TIM12->CCR2 = (uint32_t)(-channel_b) * 4199u / 1000u;
    }
}

static void motor_brake(void)
{
#if PART2_ENABLE_MOTORS
    /* AT8236 IN1=IN2=1 selects dynamic braking. CCR=ARR+1 is continuously high. */
    TIM4->CCR1 = TIM4->ARR + 1u;
    TIM4->CCR2 = TIM4->ARR + 1u;
    TIM12->CCR1 = TIM12->ARR + 1u;
    TIM12->CCR2 = TIM12->ARR + 1u;
#else
    motor_set(0, 0);
#endif
}

/* ================================================================== main === */
int main(void)
{
    const uint32_t reset = RCC->CSR;
    boot_flags = (reset >> 24) & 0xfeu;
    if (!(reset & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) &&
        (overflow_marker & ~0xffu) == OVERFLOW_MAGIC)
        previous_overflow = overflow_marker & 0xffu;
    overflow_marker = 0u;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    key2_init();                /* OLED carrier K2 on PB11: free exploration */
    init_measurement_clock();
    MX_DMA_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();
    uart4_init();
#if !PART2_ENABLE_MOTORS
    uart2_bench_init();
#endif
    adc_init();
    init_left_encoder();
    init_right_encoder();
    motor_init();       /* 上电两路都为 0，电机不转 */

    printf("\r\n========================================\r\n");
    printf("[BOOT] EBU6470U AMR\r\n");
    printf("[BOOT] SYSCLK = %lu Hz\r\n", (unsigned long)HAL_RCC_GetSysClockFreq());

    /* ---- I2C bus ---- */
    i2c_bus_recover();
    i2c_scan();
    if (i2c_count == 0u) { i2c_bus_recover(); HAL_Delay(5); i2c_scan(); }

    printf("[I2C] found %u device(s):", (unsigned)i2c_count);
    for (uint8_t i = 0; i < i2c_count; i++) printf(" 0x%02X", i2c_found[i]);
    printf("\r\n");

    {
        uint8_t who = 0;
        HAL_StatusTypeDef st = imu_read(0x75u, &who, 1u);
        imu_ok = st == HAL_OK && imu_configure();
        printf("[IMU] WHO_AM_I=0x%02X st=%d -> %s\r\n", who, (int)st,
               imu_ok ? "OK" : "FAIL");
    }

    printf(AMR_ENABLE_OLED ? "[OLED] initialization scheduled after stable IMU samples\r\n" :
                            "[OLED] I2C access disabled\r\n");

    /* ---- 雷达在 RTOS 对象建好之后再启动，避免 DMA 中断早于队列创建 ---- */

    /* ---- RTOS 对象 ---- */
    printf("[RTOS] kernel init...\r\n");
    if (osKernelInitialize() != osOK) Error_Handler();
    printf("[RTOS] kernel ok\r\n");

    const osMessageQueueAttr_t lidar = { .name = "Q_Lidar" };
    const osMessageQueueAttr_t commands = { .name = "Q_Cmd" };
    const osMessageQueueAttr_t paths = { .name = "Q_Path" };
    const osSemaphoreAttr_t imu_trigger = { .name = "TIM2_IMU" };
    Q_Lidar = osMessageQueueNew(4u, sizeof(LidarChunk_t), &lidar);
    Q_Cmd = osMessageQueueNew(8u, sizeof(Cmd_t), &commands);
    Q_Path = osMessageQueueNew(2u, sizeof(PathMessage), &paths);
    Sem_IMU = osSemaphoreNew(1u, 0u, &imu_trigger);
    printf("[RTOS] objects q=%p/%p/%p sem=%p\r\n",
           (void *)Q_Lidar, (void *)Q_Cmd, (void *)Q_Path, (void *)Sem_IMU);

    if (!Q_Lidar || !Q_Cmd || !Q_Path || !Sem_IMU) {
        printf("[RTOS] object create FAILED\r\n");
        Error_Handler();
    }

    hTaskIMU   = osThreadNew(Task_IMU,   NULL, &attrIMU);
    hTaskLidar = osThreadNew(Task_Lidar, NULL, &attrLidar);
    hTaskCtrl  = osThreadNew(Task_Ctrl,  NULL, &attrCtrl);
    if (AMR_ENABLE_OLED) hTaskUI = osThreadNew(Task_UI, NULL, &attrUI);
    hTaskRx    = osThreadNew(Task_Rx,    NULL, &attrRx);
    hTaskPlan  = osThreadNew(Task_Plan,  NULL, &attrPlan);
    hTaskTx    = osThreadNew(Task_Tx,    NULL, &attrTx);
    printf("[RTOS] tasks %p/%p/%p/%p\r\n",
           (void *)hTaskIMU, (void *)hTaskLidar,
           (void *)hTaskCtrl, (void *)hTaskUI);
    if (!hTaskIMU || !hTaskLidar || !hTaskCtrl || (AMR_ENABLE_OLED && !hTaskUI) ||
        !hTaskRx || !hTaskPlan || !hTaskTx) {
        printf("[RTOS] thread create FAILED\r\n");
        Error_Handler();
    }

    /* ---- 雷达改为在 Task_Lidar 里启动（见任务实现），
            避免在调度器启动前操作 UART/DMA ---- */

    tim2_init_10ms();

    printf("[RTOS] start, tick = %lu Hz\r\n", (unsigned long)osKernelGetTickFreq());
    (void)osKernelStart();
    Error_Handler();
}

/* ============================================================ callbacks ==== */
static void lidar_queue_half(uint8_t half)
{
    if (lidar_receiving && Q_Lidar != NULL) {
        const LidarChunk_t chunk = {
            .sequence = ++lidar_cb,
            .tick = osKernelGetTickCount(),
            .half = half,
        };
        __DMB();
        if (osMessageQueuePut(Q_Lidar, &chunk, 0u, 0u) != osOK) {
            ++lidar_queue_drop;
        }
    }
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        lidar_queue_half(0u);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        lidar_queue_half(1u);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        ++lidar_err;
        lidar_last_uart_error = huart->ErrorCode;
        lidar_receiving = 0u;
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_DISABLE_IT(huart, UART_IT_ERR);
        __HAL_UART_DISABLE_IT(huart, UART_IT_PE);
        HAL_NVIC_DisableIRQ(USART1_IRQn);
    }
}

static void command_interrupt(USART_TypeDef *port)
{
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    const uint32_t status = port->SR;
    if ((status & (USART_SR_RXNE | errors)) != 0u) {
        const uint8_t byte = (uint8_t)port->DR;
        receive_byte(byte, (status & errors) != 0u);
    }
}

void UART4_IRQHandler(void) { command_interrupt(UART4); }
#if !PART2_ENABLE_MOTORS
void USART2_IRQHandler(void) { command_interrupt(USART2); }
#endif
void DMA1_Stream4_IRQHandler(void)   { HAL_DMA_IRQHandler(&hdma_uart4_tx); }
void I2C1_EV_IRQHandler(void)        { HAL_I2C_EV_IRQHandler(&hi2c1); }
void I2C1_ER_IRQHandler(void)        { HAL_I2C_ER_IRQHandler(&hi2c1); }

/* ================================================================ system ===*/
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM       = 8;
    RCC_OscInitStruct.PLL.PLLN       = 84;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = 2;
    RCC_OscInitStruct.PLL.PLLR       = 2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
        Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin   = GPIO_PIN_5;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 100000;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();

    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 460800;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* 优先级必须 >= configMAX_SYSCALL_INTERRUPT_PRIORITY(默认 5)：
       DMA2_Stream2 的回调里会调 osMessageQueuePut()（FreeRTOS API），
       优先级 0 会让 configASSERT 直接死循环——之前"打完 wait 20ms 就死"就是这个。 */
    HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 6, 0);       /* USART1_RX */
    HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

    HAL_NVIC_SetPriority(UART4_IRQn, 6, 0);              /* UART4 TC  */
    HAL_NVIC_EnableIRQ(UART4_IRQn);
}

/* printf over SWO: bounded wait, then drop the character */
int __io_putchar(int ch)
{
    uint32_t guard = 0u;
    while (ITM->PORT[0].u32 == 0u) {
        if (++guard > 3000u) return ch;
    }
    ITM->PORT[0].u8 = (uint8_t)ch;
    return ch;
}

void Error_Handler(void)
{
    __disable_irq();
    if (__HAL_RCC_TIM4_IS_CLK_ENABLED() && __HAL_RCC_TIM12_IS_CLK_ENABLED()) {
        motor_set(0, 0);
    }
    while (1) { }
}

void vApplicationMallocFailedHook(void)
{
    Error_Handler();
}

void vApplicationStackOverflowHook(TaskHandle_t handle, char *name)
{
    (void)name;
    /* No formatting, heap or RTOS calls on a possibly corrupt task stack. */
    overflow_marker = OVERFLOW_MAGIC | (handle == hTaskPlan ? 1u : handle == hTaskCtrl ? 2u :
        handle == hTaskIMU ? 3u : handle == hTaskLidar ? 4u : handle == hTaskRx ? 5u :
        handle == hTaskTx ? 6u : handle == hTaskUI ? 7u : 8u);
    Error_Handler();
}
