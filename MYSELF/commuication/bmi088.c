/**
 * @file bmi088.c
 * @brief 达妙 DM-MC02 / STM32H723 板载 BMI088 C99 驱动 + VQF 姿态解算 + 板载加热电阻温控。
 *
 * 对应硬件:
 *   SPI2:  PB13 -> SCK, PC1 -> MOSI, PC2_C -> MISO
 *   PC0   -> 加速度计 CS(低有效)
 *   PC3   -> 陀螺仪 CS(低有效)
 *   TIM3_CH4 / PB1 -> 加热电阻 PWM(温控, 恒温 50℃, 参考 dm02_test_pure)
 *
 * 使用方法:
 *   1. 在 MX_SPI2_Init() / MX_GPIO_Init() / MX_TIM3_Init() 之后调用 BMI088_Init()。
 *   2. 可选: BMI088_CalibrateGyroBias(2000, 1) 做静态零偏标定。
 *   3. 主循环调用 BMI088_work()。
 *   4. 需要温控时调用 BMI088_SetHeaterEnable(1)。
 *
 * 注意:
 *   - 姿态解算使用 VQF(6D 模式, 无磁力计), yaw 由陀螺仪积分得到, 会缓慢漂移。
 *   - VQF 内部按 1kHz 采样周期建模(gyrTs = accTs = 0.001f)。
 *   - 温控为纯 PID 恒温, 目标温度默认 50℃。
 */

#include "bmi088.h"

#include <math.h>
#include <stddef.h>

/* -------------------------------------------------------------------------- */
/* BMI088 寄存器                                                               */
/* -------------------------------------------------------------------------- */

#define BMI088_ACC_CHIP_ID          0x00U
#define BMI088_ACC_DATA             0x12U
#define BMI088_ACC_TEMP             0x22U
#define BMI088_ACC_CONF             0x40U
#define BMI088_ACC_RANGE            0x41U
#define BMI088_ACC_PWR_CONF         0x7CU
#define BMI088_ACC_PWR_CTRL         0x7DU
#define BMI088_ACC_SOFTRESET        0x7EU

#define BMI088_GYRO_CHIP_ID         0x00U
#define BMI088_GYRO_DATA            0x02U
#define BMI088_GYRO_RANGE           0x0FU
#define BMI088_GYRO_BANDWIDTH       0x10U
#define BMI088_GYRO_LPM1            0x11U
#define BMI088_GYRO_SOFTRESET       0x14U

#define BMI088_ACC_CHIP_ID_VALUE    0x1EU
#define BMI088_GYRO_CHIP_ID_VALUE   0x0FU
#define BMI088_SPI_READ_MASK        0x80U
#define BMI088_SPI_TIMEOUT_MS       1000U

/* 量程 ±6g, 1 LSB 对应的 g 值 */
#define BMI088_ACCEL_6G_SEN_G       (6.0f / 32767.0f)
/* 量程 ±2000 dps, 1 LSB 对应的 rad/s */
#define BMI088_GYRO_2000_SEN_RAD_S  ((2000.0f * 0.01745329251994329577f) / 32767.0f)

#define BMI088_GRAVITY_MPS2         9.80665f
#define BMI088_PI                   3.14159265358979323846f
#define BMI088_RAD_TO_DEG           (180.0f / BMI088_PI)
#define BMI088_DEG_TO_RAD           (BMI088_PI / 180.0f)
#define BMI088_DT_MAX               0.1f

/* VQF 固定采样周期(1kHz) */
#define BMI088_VQF_TS               0.001f

/* 温控 PID 参数(参考 dm02_test_pure) */
#define BMI088_HEATER_TIMER         htim3
#define BMI088_HEATER_CHANNEL       TIM_CHANNEL_4
#define BMI088_HEATER_NOMINAL_V     25.2f
#define BMI088_HEATER_TARGET_DEF    50.0f
#define BMI088_HEATER_KP            100.0f
#define BMI088_HEATER_KI            10.0f
#define BMI088_HEATER_KD            0.0f
#define BMI088_HEATER_I_MAX         300.0f
#define BMI088_HEATER_OUT_MAX       500.0f
#define BMI088_HEATER_PREHEAT_POWER 1000.0f   /* 预热功率(参考 dm02) */
#define BMI088_HEATER_PREHEAT_BASE  45.0f     /* 低于该温度进入预热段 */
#define BMI088_HEATER_DT            0.128f
#define BMI088_HEATER_PERIOD_MS     128U
#define BMI088_HEATER_PWM_MAX       10000.0f

/* 50℃ 热态自动零偏标定参数 */
#define BMI088_HOT_CAL_TEMP         48.0f    /* 温度达到该值后开始累积 */
#define BMI088_HOT_CAL_MEAN_MAX     0.02f    /* 2s 均值阈值 rad/s(约1.15deg/s, 拒绝持续旋转) */
#define BMI088_HOT_CAL_ACC_TOL      1.5f     /* 加速度模长容差 m/s^2 */
#define BMI088_HOT_CAL_SAMPLES      2000U    /* 约 2s @1kHz */
#define BMI088_HOT_CAL_STD_MAX      0.08f    /* 样本标准差阈值 rad/s(约4.6deg/s, 容忍振动) */


/* -------------------------------------------------------------------------- */
/* 对外数据(全局数组)                                                          */
/* -------------------------------------------------------------------------- */

volatile float INS_angle[3] = {0.0f, 0.0f, 0.0f};                  // 角度 yaw/pitch/roll (rad)
volatile float INS_angle_deg[3] = {0.0f, 0.0f, 0.0f};              // 角度 (deg)
volatile float gyro[3] = {0.0f, 0.0f, 0.0f};                       // 角速度 (rad/s)
volatile float BMI088_angular_acceleration[3] = {0.0f, 0.0f, 0.0f};// 角加速度 (rad/s^2)
volatile float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};             // 四元数 w/x/y/z
volatile float accelerometer[3] = {0.0f, 0.0f, 0.0f};              // 加速度 (g)
volatile float BMI088_accel_mps2[3] = {0.0f, 0.0f, 0.0f};          // 加速度 (m/s^2)
volatile float BMI088_temperature_c = 0.0f;                                    // 温度 (℃)
volatile float BMI088_gyro_bias[3] = {0.0f, 0.0f, 0.0f};           // 静态零偏 (rad/s)（标定值）
volatile uint8_t BMI088_ready = 0U;                                            // 就绪标志(0未就绪，1就绪)  

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                    */
/* -------------------------------------------------------------------------- */

static Vqf bmi088_vqf;

static uint8_t bmi088_temperature_valid = 0U;
static uint32_t bmi088_last_temperature_ms = 0U;

static uint8_t bmi088_last_work_tick_valid = 0U;
static uint32_t bmi088_last_work_tick_ms = 0U;

/* 角加速度计算 */
static float bmi088_last_gyro[3] = {0.0f, 0.0f, 0.0f};
static uint8_t bmi088_gyro_prev_valid = 0U;

/* 温控状态 */
static uint8_t bmi088_heater_enable = 0U;
static float bmi088_heater_target_c = BMI088_HEATER_TARGET_DEF;
static float bmi088_heater_integral = 0.0f;
static float bmi088_heater_pre_error = 0.0f;
static uint8_t bmi088_heater_preheat_done = 0U;
static uint32_t bmi088_last_heater_ms = 0U;
static float bmi088_power_voltage = BMI088_HEATER_NOMINAL_V; /* 无 ADC 时默认按标称电压 */

/* 0=使用 dm02 的 50℃ 固定零偏修正; 1=已做运行时标定, 改用实测零偏 */

/* 50℃ 热态自动零偏标定(非阻塞): 每 2000 个样本(约 2s)评估一次静止性 */
static uint8_t  bmi088_hot_cal_done = 0U;
static uint32_t bmi088_hot_cal_count = 0U;
static double   bmi088_hot_cal_sum[3] = {0.0, 0.0, 0.0};
static double   bmi088_hot_cal_sumsq[3] = {0.0, 0.0, 0.0};
volatile uint8_t BMI088_hot_calibrated = 0U;

/* -------------------------------------------------------------------------- */
/* 基础数学与 SPI 工具                                                         */
/* -------------------------------------------------------------------------- */

static float bmi088_clampf(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static int16_t bmi088_make_int16_le(uint8_t lsb, uint8_t msb)
{
    uint16_t value = (uint16_t)lsb | ((uint16_t)msb << 8U);
    return (int16_t)value;
}

static int bmi088_spi_transfer(
    GPIO_TypeDef *cs_port,
    uint16_t cs_pin,
    uint8_t *tx,
    uint8_t *rx,
    uint16_t length)
{
    HAL_StatusTypeDef status;

    if ((cs_port == NULL) || (tx == NULL) || (rx == NULL) || (length == 0U)) {
        return 0;
    }

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(
        &hspi2, tx, rx, length, BMI088_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);

    return (status == HAL_OK) ? 1 : 0;
}

static int bmi088_accel_read(uint8_t address, uint8_t *data, uint16_t length)
{
    uint8_t tx[8] = {0};
    uint8_t rx[8] = {0};
    uint16_t i;

    if ((data == NULL) || (length == 0U) || (length > 6U)) {
        return 0;
    }

    /* 加速度计读取需要额外发送一个 dummy 字节 */
    tx[0] = (uint8_t)(address | BMI088_SPI_READ_MASK);
    if (!bmi088_spi_transfer(GPIOC, GPIO_PIN_0, tx, rx, (uint16_t)(length + 2U))) {
        return 0;
    }

    for (i = 0U; i < length; ++i) {
        data[i] = rx[i + 2U];
    }
    return 1;
}

static int bmi088_gyro_read(uint8_t address, uint8_t *data, uint16_t length)
{
    uint8_t tx[7] = {0};
    uint8_t rx[7] = {0};
    uint16_t i;

    if ((data == NULL) || (length == 0U) || (length > 6U)) {
        return 0;
    }

    /* 陀螺仪读取没有 dummy 字节 */
    tx[0] = (uint8_t)(address | BMI088_SPI_READ_MASK);
    if (!bmi088_spi_transfer(GPIOC, GPIO_PIN_3, tx, rx, (uint16_t)(length + 1U))) {
        return 0;
    }

    for (i = 0U; i < length; ++i) {
        data[i] = rx[i + 1U];
    }
    return 1;
}

static int bmi088_accel_write(uint8_t address, uint8_t value)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0};

    tx[0] = (uint8_t)(address & 0x7FU);
    tx[1] = value;
    return bmi088_spi_transfer(GPIOC, GPIO_PIN_0, tx, rx, 2U);
}

static int bmi088_gyro_write(uint8_t address, uint8_t value)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0};

    tx[0] = (uint8_t)(address & 0x7FU);
    tx[1] = value;
    return bmi088_spi_transfer(GPIOC, GPIO_PIN_3, tx, rx, 2U);
}

static int bmi088_probe_accel(void)
{
    uint8_t chip_id = 0U;
    uint32_t retry;

    for (retry = 0U; retry < 20U; ++retry) {
        if (bmi088_accel_read(BMI088_ACC_CHIP_ID, &chip_id, 1U)
            && (chip_id == BMI088_ACC_CHIP_ID_VALUE)) {
            return 1;
        }
        HAL_Delay(10U);
    }
    return 0;
}

static int bmi088_probe_gyro(void)
{
    uint8_t chip_id = 0U;
    uint32_t retry;

    for (retry = 0U; retry < 20U; ++retry) {
        if (bmi088_gyro_read(BMI088_GYRO_CHIP_ID, &chip_id, 1U)
            && (chip_id == BMI088_GYRO_CHIP_ID_VALUE)) {
            return 1;
        }
        HAL_Delay(10U);
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/* 数据读取与单位转换                                                          */
/* -------------------------------------------------------------------------- */

static int bmi088_read_accel_raw(int16_t raw[3])
{
    uint8_t data[6];

    if (!bmi088_accel_read(BMI088_ACC_DATA, data, sizeof(data))) {
        return 0;
    }

    raw[0] = bmi088_make_int16_le(data[0], data[1]);
    raw[1] = bmi088_make_int16_le(data[2], data[3]);
    raw[2] = bmi088_make_int16_le(data[4], data[5]);
    return 1;
}

static int bmi088_read_gyro_raw(int16_t raw[3])
{
    uint8_t data[6];

    if (!bmi088_gyro_read(BMI088_GYRO_DATA, data, sizeof(data))) {
        return 0;
    }

    raw[0] = bmi088_make_int16_le(data[0], data[1]);
    raw[1] = bmi088_make_int16_le(data[2], data[3]);
    raw[2] = bmi088_make_int16_le(data[4], data[5]);
    return 1;
}

static int bmi088_read_temperature(float *temperature_c)
{
    uint8_t data[2];
    int32_t raw;
    float value;

    if ((temperature_c == NULL)
        || !bmi088_accel_read(BMI088_ACC_TEMP, data, sizeof(data))) {
        return 0;
    }

    raw = ((int32_t)data[0] << 3) | ((int32_t)data[1] >> 5);
    if ((raw & 0x0400) != 0) {
        raw -= 0x0800;
    }

    value = 23.0f + (float)raw * 0.125f;
    *temperature_c = value;
    return 1;
}

static void bmi088_convert_accel(const int16_t raw[3])
{
    accelerometer[0] = (float)raw[0] * BMI088_ACCEL_6G_SEN_G;
    accelerometer[1] = (float)raw[1] * BMI088_ACCEL_6G_SEN_G;
    accelerometer[2] = (float)raw[2] * BMI088_ACCEL_6G_SEN_G;

    BMI088_accel_mps2[0] = accelerometer[0] * BMI088_GRAVITY_MPS2;
    BMI088_accel_mps2[1] = accelerometer[1] * BMI088_GRAVITY_MPS2;
    BMI088_accel_mps2[2] = accelerometer[2] * BMI088_GRAVITY_MPS2;
}

static void bmi088_convert_gyro(const int16_t raw[3])
{
    float gx = (float)raw[0] * BMI088_GYRO_2000_SEN_RAD_S - BMI088_gyro_bias[0];
    float gy = (float)raw[1] * BMI088_GYRO_2000_SEN_RAD_S - BMI088_gyro_bias[1];
    float gz = (float)raw[2] * BMI088_GYRO_2000_SEN_RAD_S - BMI088_gyro_bias[2];


    gyro[0] = gx;
    gyro[1] = gy;
    gyro[2] = gz;
}

/* -------------------------------------------------------------------------- */
/* 姿态解算(VQF)                                                               */
/* -------------------------------------------------------------------------- */

static void bmi088_hot_cal_reset(void)
{
    uint16_t i;
    bmi088_hot_cal_count = 0U;
    for (i = 0U; i < 3U; ++i) {
        bmi088_hot_cal_sum[i] = 0.0;
        bmi088_hot_cal_sumsq[i] = 0.0;
    }
}

static void bmi088_hot_cal_step(void)
{
    uint16_t i;

    if (bmi088_hot_cal_done != 0U) {
        return;
    }

    if (BMI088_temperature_c < BMI088_HOT_CAL_TEMP) {
        bmi088_hot_cal_reset();
        return;
    }

    /* 持续累积, 用 2s 的均值和方差判断: 均值小=没有持续旋转, 方差小=不是剧烈运动。
       振动是零均值的, 会被平均掉, 所以不需要瞬时完全静止。 */
    for (i = 0U; i < 3U; ++i) {
        bmi088_hot_cal_sum[i] += (double)gyro[i];
        bmi088_hot_cal_sumsq[i] += (double)gyro[i] * (double)gyro[i];
    }
    bmi088_hot_cal_count++;

    if (bmi088_hot_cal_count >= BMI088_HOT_CAL_SAMPLES) {
        double mean[3];
        double mean_norm2 = 0.0;
        double var_total = 0.0;

        for (i = 0U; i < 3U; ++i) {
            mean[i] = bmi088_hot_cal_sum[i] / (double)bmi088_hot_cal_count;
            mean_norm2 += mean[i] * mean[i];
            var_total += bmi088_hot_cal_sumsq[i] / (double)bmi088_hot_cal_count
                       - mean[i] * mean[i];
        }

        /* 均值小(无持续旋转) 且 方差小(无剧烈运动) -> 认为可作为零偏 */
        if ((mean_norm2 < (BMI088_HOT_CAL_MEAN_MAX * BMI088_HOT_CAL_MEAN_MAX))
            && (var_total < (BMI088_HOT_CAL_STD_MAX * BMI088_HOT_CAL_STD_MAX))) {
            for (i = 0U; i < 3U; ++i) {
                BMI088_gyro_bias[i] += (float)mean[i];
            }
            bmi088_hot_cal_done = 1U;
            BMI088_hot_calibrated = 1U;
        }
        bmi088_hot_cal_reset();
    }
}

static void bmi088_update_angle(void)
{
    const float q0 = quat[0];
    const float q1 = quat[1];
    const float q2 = quat[2];
    const float q3 = quat[3];
    float pitch_sin;

    INS_angle_deg[0] = atan2f(
        2.0f * (q0 * q3 + q1 * q2),
        2.0f * (q0 * q0 + q1 * q1) - 1.0f) * BMI088_RAD_TO_DEG;

    pitch_sin = -2.0f * (q1 * q3 - q0 * q2);
    INS_angle_deg[1] = asinf(bmi088_clampf(pitch_sin, -1.0f, 1.0f)) * BMI088_RAD_TO_DEG;

    INS_angle_deg[2] = atan2f(
        2.0f * (q0 * q1 + q2 * q3),
        2.0f * (q0 * q0 + q3 * q3) - 1.0f) * BMI088_RAD_TO_DEG;

    INS_angle[0] = INS_angle_deg[0] * BMI088_DEG_TO_RAD;
    INS_angle[1] = INS_angle_deg[1] * BMI088_DEG_TO_RAD;
    INS_angle[2] = INS_angle_deg[2] * BMI088_DEG_TO_RAD;
}

/* -------------------------------------------------------------------------- */
/* 温控(纯 PID 恒温)                                                           */
/* -------------------------------------------------------------------------- */

static void bmi088_heater_update(void)
{
    float err, p_out, i_out, d_out, tmp, pwm;
    float p_voltage;

    if (!bmi088_heater_enable) {
        __HAL_TIM_SET_COMPARE(&BMI088_HEATER_TIMER, BMI088_HEATER_CHANNEL, 0U);
        return;
    }

    /* 防止 NaN 烧板 */
    if (!isfinite(BMI088_temperature_c)) {
        __HAL_TIM_SET_COMPARE(&BMI088_HEATER_TIMER, BMI088_HEATER_CHANNEL, 0U);
        return;
    }

    /* 预热判断: 低于 45℃ 用满功率预热, 达到 45℃ 后切 PID 恒温(参考 dm02) */
    if (BMI088_temperature_c < BMI088_HEATER_PREHEAT_BASE) {
        bmi088_heater_preheat_done = 0U;
    } else {
        bmi088_heater_preheat_done = 1U;
    }

    if (!bmi088_heater_preheat_done) {
        /* 预热段: 固定满功率 */
        tmp = BMI088_HEATER_PREHEAT_POWER;
    } else {
        /* PID 恒温段 */
        err = bmi088_heater_target_c - BMI088_temperature_c;

        /* 积分限幅 ±I_MAX/K_I */
        bmi088_heater_integral += err * BMI088_HEATER_DT;
        bmi088_heater_integral = bmi088_clampf(
            bmi088_heater_integral,
            -BMI088_HEATER_I_MAX / BMI088_HEATER_KI,
            BMI088_HEATER_I_MAX / BMI088_HEATER_KI);

        p_out = BMI088_HEATER_KP * err;
        i_out = BMI088_HEATER_KI * bmi088_heater_integral;
        if (BMI088_HEATER_KD > 0.0f) {
            d_out = BMI088_HEATER_KD * (err - bmi088_heater_pre_error) / BMI088_HEATER_DT;
        } else {
            d_out = 0.0f;
        }
        bmi088_heater_pre_error = err;

        tmp = p_out + i_out + d_out;
        tmp = bmi088_clampf(tmp, -BMI088_HEATER_OUT_MAX, BMI088_HEATER_OUT_MAX);
    }

    /* 功率归一化到实际供电电压 */
    p_voltage = bmi088_power_voltage;
    if (p_voltage < 1.0f) {
        p_voltage = BMI088_HEATER_NOMINAL_V;
    }
    pwm = tmp / (p_voltage * p_voltage)
        * (BMI088_HEATER_NOMINAL_V * BMI088_HEATER_NOMINAL_V);
    pwm = bmi088_clampf(pwm, 0.0f, BMI088_HEATER_PWM_MAX);

    __HAL_TIM_SET_COMPARE(&BMI088_HEATER_TIMER, BMI088_HEATER_CHANNEL, (uint32_t)pwm);
}

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                    */
/* -------------------------------------------------------------------------- */

int BMI088_Init(void)
{
    BMI088_ready = 0U;
    bmi088_temperature_valid = 0U;
    bmi088_last_work_tick_valid = 0U;
    bmi088_last_temperature_ms = HAL_GetTick();
    bmi088_last_heater_ms = HAL_GetTick();
    bmi088_gyro_prev_valid = 0U;
    bmi088_heater_integral = 0.0f;
    bmi088_heater_pre_error = 0.0f;
    bmi088_hot_cal_done = 0U;
    BMI088_hot_calibrated = 0U;
    bmi088_hot_cal_reset();

    quat[0] = 1.0f;
    quat[1] = 0.0f;
    quat[2] = 0.0f;
    quat[3] = 0.0f;
    INS_angle[0] = 0.0f;
    INS_angle[1] = 0.0f;
    INS_angle[2] = 0.0f;
    INS_angle_deg[0] = 0.0f;
    INS_angle_deg[1] = 0.0f;
    INS_angle_deg[2] = 0.0f;
    BMI088_angular_acceleration[0] = 0.0f;
    BMI088_angular_acceleration[1] = 0.0f;
    BMI088_angular_acceleration[2] = 0.0f;

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);
    HAL_Delay(10U);

    if (!bmi088_probe_accel() || !bmi088_probe_gyro()) {
        return 0;
    }

    /* 加速度计软复位 */
    if (!bmi088_accel_write(BMI088_ACC_SOFTRESET, 0xB6U)) {
        return 0;
    }
    HAL_Delay(50U);
    if (!bmi088_probe_accel()) {
        return 0;
    }

    /* 加速度计: 正常模式, 1600 Hz ODR, ±6g */
    if (!bmi088_accel_write(BMI088_ACC_PWR_CTRL, 0x04U)) {
        return 0;
    }
    HAL_Delay(5U);

    if (!bmi088_accel_write(BMI088_ACC_PWR_CONF, 0x00U)) {
        return 0;
    }
    HAL_Delay(5U);

    if (!bmi088_accel_write(BMI088_ACC_CONF, 0xACU)) {
        return 0;
    }

    if (!bmi088_accel_write(BMI088_ACC_RANGE, 0x01U)) {
        return 0;
    }

    /* 陀螺仪软复位 */
    if (!bmi088_gyro_write(BMI088_GYRO_SOFTRESET, 0xB6U)) {
        return 0;
    }
    HAL_Delay(30U);
    if (!bmi088_probe_gyro()) {
        return 0;
    }

    /* 陀螺仪: ±2000 dps, 2000 Hz ODR / 532 Hz bandwidth */
    if (!bmi088_gyro_write(BMI088_GYRO_RANGE, 0x00U)) {
        return 0;
    }

    if (!bmi088_gyro_write(BMI088_GYRO_BANDWIDTH, 0x01U)) {
        return 0;
    }

    if (!bmi088_gyro_write(BMI088_GYRO_LPM1, 0x00U)) {
        return 0;
    }

    BMI088_gyro_bias[0] = 0.0f;
    BMI088_gyro_bias[1] = 0.0f;
    BMI088_gyro_bias[2] = 0.0f;

    /* 初始化 VQF(6D, 1kHz) */
    Vqf_Init(&bmi088_vqf, BMI088_VQF_TS, BMI088_VQF_TS);

    /* 启动加热 PWM(占空比 0, 由温控接口驱动) */
    HAL_TIM_PWM_Start(&BMI088_HEATER_TIMER, BMI088_HEATER_CHANNEL);
    __HAL_TIM_SET_COMPARE(&BMI088_HEATER_TIMER, BMI088_HEATER_CHANNEL, 0U);

    bmi088_last_work_tick_ms = HAL_GetTick();
    bmi088_last_work_tick_valid = 1U;
    BMI088_ready = 1U;

    return 1;
}

int BMI088_Update(float dt_seconds)
{
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    uint32_t now_ms;
    uint16_t i;

    if (BMI088_ready == 0U) {
        return 0;
    }

    if (!bmi088_read_accel_raw(accel_raw) || !bmi088_read_gyro_raw(gyro_raw)) {
        return 0;
    }

    /* 温度读取(100ms 周期): 放在转换前, 让 50℃ 零偏修正使用最新温度 */
    now_ms = HAL_GetTick();
    if ((bmi088_temperature_valid == 0U)
        || ((now_ms - bmi088_last_temperature_ms) >= 100U)) {
        float temperature;
        if (bmi088_read_temperature(&temperature)) {
            BMI088_temperature_c = temperature;
            bmi088_temperature_valid = 1U;
            bmi088_last_temperature_ms = now_ms;
        }
    }

    bmi088_convert_accel(accel_raw);
    bmi088_convert_gyro(gyro_raw);

    /* 50℃ 热态自动零偏标定(非阻塞) */
    bmi088_hot_cal_step();

    /* 角加速度 = 角速度差分 */
    if (bmi088_gyro_prev_valid != 0U
        && isfinite(dt_seconds)
        && (dt_seconds > 0.0f)
        && (dt_seconds <= BMI088_DT_MAX)) {
        for (i = 0U; i < 3U; ++i) {
            BMI088_angular_acceleration[i] =
                (gyro[i] - bmi088_last_gyro[i]) / dt_seconds;
        }
    } else {
        for (i = 0U; i < 3U; ++i) {
            BMI088_angular_acceleration[i] = 0.0f;
        }
    }
    for (i = 0U; i < 3U; ++i) {
        bmi088_last_gyro[i] = gyro[i];
    }
    bmi088_gyro_prev_valid = 1U;

    /* VQF 姿态解算(按 1kHz 建模) */
    if (isfinite(dt_seconds) && (dt_seconds > 0.0f) && (dt_seconds <= BMI088_DT_MAX)) {
        float vqf_q[4];
        float vqf_gyr[3];
        float vqf_acc[3];
        vqf_gyr[0] = gyro[0];
        vqf_gyr[1] = gyro[1];
        vqf_gyr[2] = gyro[2];
        vqf_acc[0] = BMI088_accel_mps2[0];
        vqf_acc[1] = BMI088_accel_mps2[1];
        vqf_acc[2] = BMI088_accel_mps2[2];
        Vqf_UpdateGyr(&bmi088_vqf, vqf_gyr);
        Vqf_UpdateAcc(&bmi088_vqf, vqf_acc);
        Vqf_GetQuat6D(&bmi088_vqf, vqf_q);
        quat[0] = vqf_q[0];
        quat[1] = vqf_q[1];
        quat[2] = vqf_q[2];
        quat[3] = vqf_q[3];
        bmi088_update_angle();
    }

    /* 温控(128ms 周期) */
    if ((now_ms - bmi088_last_heater_ms) >= BMI088_HEATER_PERIOD_MS) {
        bmi088_last_heater_ms = now_ms;
        bmi088_heater_update();
    }

    return 1;
}

void BMI088_work(void)
{
    uint32_t now_ms;
    uint32_t elapsed_ms;
    float dt_seconds;

    if (BMI088_ready == 0U) {
        return;
    }

    now_ms = HAL_GetTick();

    if (bmi088_last_work_tick_valid == 0U) {
        bmi088_last_work_tick_ms = now_ms;
        bmi088_last_work_tick_valid = 1U;
        return;
    }

    elapsed_ms = now_ms - bmi088_last_work_tick_ms;
    if (elapsed_ms == 0U) {
        return;
    }

    bmi088_last_work_tick_ms = now_ms;
    dt_seconds = (float)elapsed_ms * 0.001f;

    /* 调度器停顿太久时丢弃本帧积分, 由 VQF 自行收敛 */
    if (dt_seconds > BMI088_DT_MAX) {
        dt_seconds = BMI088_VQF_TS;
    }

    (void)BMI088_Update(dt_seconds);
}

int BMI088_CalibrateGyroBias(uint16_t sample_count, uint16_t delay_ms)
{
    int16_t raw[3];
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    uint16_t i;
    double inv_count;

    if ((BMI088_ready == 0U) || (sample_count == 0U)) {
        return 0;
    }

    for (i = 0U; i < sample_count; ++i) {
        if (!bmi088_read_gyro_raw(raw)) {
            return 0;
        }

        sum_x += (double)raw[0] * (double)BMI088_GYRO_2000_SEN_RAD_S;
        sum_y += (double)raw[1] * (double)BMI088_GYRO_2000_SEN_RAD_S;
        sum_z += (double)raw[2] * (double)BMI088_GYRO_2000_SEN_RAD_S;

        if (delay_ms != 0U) {
            HAL_Delay(delay_ms);
        }
    }

    inv_count = 1.0 / (double)sample_count;
    BMI088_gyro_bias[0] = (float)(sum_x * inv_count);
    BMI088_gyro_bias[1] = (float)(sum_y * inv_count);
    BMI088_gyro_bias[2] = (float)(sum_z * inv_count);

    /* 做了本机实测标定, 之后不再叠加 dm02 的 50℃ 固定偏移 */

    return 1;
}

void BMI088_ResetGyroBias(void)
{
    BMI088_gyro_bias[0] = 0.0f;
    BMI088_gyro_bias[1] = 0.0f;
    BMI088_gyro_bias[2] = 0.0f;
    /* 恢复使用 dm02 的 50℃ 固定零偏修正 */
}

void BMI088_SetHeaterEnable(uint8_t enable)
{
    if (enable != 0U) {
        bmi088_heater_enable = 1U;
    } else {
        bmi088_heater_enable = 0U;
        __HAL_TIM_SET_COMPARE(&BMI088_HEATER_TIMER, BMI088_HEATER_CHANNEL, 0U);
    }
}

void BMI088_SetHeaterTargetTemperature(float celsius)
{
    if (isfinite(celsius)) {
        bmi088_heater_target_c = celsius;
    }
}

void BMI088_SetPowerVoltage(float voltage_v)
{
    if (isfinite(voltage_v) && (voltage_v > 0.0f)) {
        bmi088_power_voltage = voltage_v;
    }
}

float BMI088_GetTemperature(void)
{
    return BMI088_temperature_c;
}

void BMI088_SetTauAcc(float tau_acc_s)
{
    if (isfinite(tau_acc_s) && (tau_acc_s > 0.0f)) {
        Vqf_SetTauAcc(&bmi088_vqf, tau_acc_s);
    }
}


void BMI088_ALL_Init(void)
{
    /* ===== 1. 初始化 BMI088 ===== */
    if (!BMI088_Init()) {
        Error_Handler();  /* SPI 通信失败或芯片没找到 */
    }

    /* ===== 2. 冷态初标定(给一个初始零偏, 上电即可用) ===== */
    BMI088_CalibrateGyroBias(1000, 1);

    /* ===== 3. 打开温控(恒温 50℃) ===== */
    BMI088_SetHeaterEnable(BMI088_HEATING_STATE);                    /* 使能温控 */
    BMI088_SetHeaterTargetTemperature(50.0f);     /* 目标温度 50℃ */
    BMI088_SetPowerVoltage(24.0f);                /* 6S 电池实测电压 */

    /* ===== 4. 50℃ 热态自动精标 =====
     * 温度升到 48℃ 以上、且检测到板子静止时, BMI088_Update 内部会
     * 自动累积约 2s 的数据, 把本机在 50℃ 下的残余零偏并入 BMI088_gyro_bias。
     * 这是非阻塞的, 不需要手动等待, 也不需要再用 dm02 的固定值。
     * 可通过 BMI088_hot_calibrated 判断是否已完成(1=完成)。
     */
}
