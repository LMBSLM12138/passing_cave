/**
 * @file bmi088.h
 * @brief 达妙 DM-MC02 / STM32H723 板载 BMI088 C99 驱动 + VQF 姿态解算 + 板载加热电阻温控。
 *
 * 硬件:
 *   SPI2:  PB13 -> SCK, PC1 -> MOSI, PC2_C -> MISO
 *   PC0   -> 加速度计 CS(低有效)
 *   PC3   -> 陀螺仪 CS(低有效)
 *   TIM3_CH4 / PB1 -> 板载加热电阻 PWM(温控, 恒温 50℃, 参考 dm02_test_pure)
 *
 * 使用方法:
 *   1. 在 MX_SPI2_Init() / MX_GPIO_Init() / MX_TIM3_Init() 之后调用 BMI088_Init()。
 *   2. 可选: BMI088_CalibrateGyroBias(2000, 1) 做静态零偏标定。
 *   3. 主循环调用 BMI088_work()。
 *   4. 需要温控时调用 BMI088_SetHeaterEnable(1)。
 *   5. 外部直接读取下面的全局数组即可(数据在每次 BMI088_work 后更新)。
 */

#ifndef __BMI088_H__
#define __BMI088_H__

#include "main.h"
#include "spi.h"
#include "tim.h"
#include "stm32h7xx_hal_spi.h"
#include "vqf.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BMI088_ACCEL_RANGE_G   6.0f
#define BMI088_GYRO_RANGE_DPS  2000.0f
#define BMI088_HEATING_STATE 0 //温控状态开关，0=关闭，1=开启

/* -------------------------------------------------------------------------- */
/* 对外数据(全局数组, 直接读取)                                                */
/* -------------------------------------------------------------------------- */

/* 欧拉角, 顺序 yaw / pitch / roll, 单位 rad */
extern volatile float INS_angle[3];
/* 欧拉角, 顺序 yaw / pitch / roll, 单位 degree */
extern volatile float INS_angle_deg[3];
/* 机体坐标系角速度, 单位 rad/s(已减静态零偏) */
extern volatile float gyro[3];
/* 机体坐标系角加速度, 单位 rad/s^2(角速度差分) */
extern volatile float BMI088_angular_acceleration[3];
/* 四元数, 顺序 w / x / y / z */
extern volatile float quat[4];
/* 加速度计输出, 单位 g */
extern volatile float accelerometer[3];
/* 加速度计输出, 单位 m/s^2 */
extern volatile float BMI088_accel_mps2[3];
/* IMU 温度, 单位 ℃ */
extern volatile float BMI088_temperature_c;
/* 静态零偏, 单位 rad/s */
extern volatile float BMI088_gyro_bias[3];
/* 初始化完成标志: 1=就绪 */
extern volatile uint8_t BMI088_ready;
/* 50℃ 热态自动零偏标定完成标志: 1=已完成 */
extern volatile uint8_t BMI088_hot_calibrated;

/* -------------------------------------------------------------------------- */
/* 基本接口                                                                    */
/* -------------------------------------------------------------------------- */

/** 初始化 BMI088 并启动 TIM3 加热 PWM(占空比 0)。@return 1 成功 0 失败 */
int BMI088_Init(void);

/** 主循环周期调用: ~1kHz 读取 + VQF 解算 + 128ms 温控 */
void BMI088_work(void);

/** 使用调用者提供的精确 dt 读取并更新。@param dt_seconds 秒, 推荐 0.001f */
int BMI088_Update(float dt_seconds);

/** 静止状态下标定三轴静态零偏。@return 1 成功 0 失败 */
int BMI088_CalibrateGyroBias(uint16_t sample_count, uint16_t delay_ms);

/** 清零静态零偏 */
void BMI088_ResetGyroBias(void);

/* -------------------------------------------------------------------------- */
/* 温控接口(板载加热电阻, 恒温 PID)                                            */
/* -------------------------------------------------------------------------- */

/** 使能/失能温控: 1=开, 0=关 */
void BMI088_SetHeaterEnable(uint8_t enable);

/** 设置温控目标温度, 单位 ℃(默认 50℃) */
void BMI088_SetHeaterTargetTemperature(float celsius);

/** 设置实际供电电压用于加热功率归一化, 单位 V(默认按标称 25.2V) */
void BMI088_SetPowerVoltage(float voltage_v);

/** 读取当前 IMU 温度, 单位 ℃ */
float BMI088_GetTemperature(void);

void BMI088_ALL_Init(void);
/* -------------------------------------------------------------------------- */
/* VQF 调参(可选, 一般不碰)                                                    */
/* -------------------------------------------------------------------------- */

/** 设置 VQF 加速度时间常数, 默认 3.0s; 摩擦轮振动场景可增大到 3~10s */
void BMI088_SetTauAcc(float tau_acc_s);

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_H__ */