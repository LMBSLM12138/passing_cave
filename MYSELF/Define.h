#ifndef __DEFINE_H
#define __DEFINE_H    

//================include相关==================
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stddef.h>
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx_hal.h"
#include "sys_timestamp.h"
#include "stm32h7xx_hal_spi.h"
#include "spi.h"
#include "tim.h"


//======BMI088相关基本参数=============
#define BMI088_HEATING_STATE 0 //温控状态开关，0=关闭，1=开启



//======底盘相关基本参数=============
#define define_Rx_longth 0.22f
#define define_Ry_longth 0.22f
#define define_Wheel_longth 0.07f//轮半径
/* ============ 【配置】随动基准/执行参数 ============ */
#define GYRO_HOLDER_YAW_OFFSET   0.0f /* 编码器固定基准（机械零位补偿）:云台转到枪管朝底盘正前方时 position_rad 应读到的值 */


//======小陀螺相关基本参数=============
#define GYRO_TURN_MAX   1200  //自转上限





//================底盘相关CAN通信路径选择部分================
#define Chassis_Confirm_FDCAN 0   //0是can1，1是can2，2是can3

_Static_assert(Chassis_Confirm_FDCAN >= 0 && Chassis_Confirm_FDCAN <= 2, "Chassis_Confirm_FDCAN must be 0, 1, or 2");

#if Chassis_Confirm_FDCAN== 0
#define Chassis_CallBack_FDCAN 0
#define Chassis_Control_FDCAN &hfdcan1
#elif Chassis_Confirm_FDCAN== 1
#define Chassis_CallBack_FDCAN 1
#define Chassis_Control_FDCAN &hfdcan2
#elif Chassis_Confirm_FDCAN== 2
#define Chassis_CallBack_FDCAN 2
#define Chassis_Control_FDCAN &hfdcan3
#endif

#define Chassis_3508_ID 0x200  ///底盘的3508电机ID，用于发送电机指令

#define Chassis_PID_OUT_MAX  1000.0f
#define Chassis_PID_OUT_MIN -1000.0f


//===============云台CAN通信路径选择部分================

//===============YAW轴电机=================
//由于我们车的构型原因，因此此处我将YAW和PITCH的通信分开
#define GYRO_HOLDER_YAW_MOTOR_ID 1U     //YAW轴电机 DM4310 电机 ID 

#define Holder_YAW_Confirm_FDCAN 0   //0是can1，1是can2，2是can3

_Static_assert(Holder_YAW_Confirm_FDCAN >= 0 && Holder_YAW_Confirm_FDCAN <= 2, "Holder_YAW_Confirm_FDCAN must be 0, 1, or 2");

#if Holder_YAW_Confirm_FDCAN== 0
#define Holder_YAW_CallBack_FDCAN 0
#define Holder_YAW_Control_FDCAN &hfdcan1

#elif Holder_YAW_Confirm_FDCAN== 1
#define Holder_YAW_CallBack_FDCAN 1
#define Holder_YAW_Control_FDCAN &hfdcan2

#elif Holder_YAW_Confirm_FDCAN== 2
#define Holder_YAW_CallBack_FDCAN 2
#define Holder_YAW_Control_FDCAN &hfdcan3

#endif

//===============PITCH轴电机=================
#define Holder_PITCH_Confirm_FDCAN 0   //0是can1，1是can2，2是can3

_Static_assert(Holder_PITCH_Confirm_FDCAN >= 0 && Holder_PITCH_Confirm_FDCAN <= 2, "Holder_PITCH_Confirm_FDCAN must be 0, 1, or 2");

#if Holder_PITCH_Confirm_FDCAN== 0
#define Holder_PITCH_CallBack_FDCAN 0
#define Holder_PITCH_Control_FDCAN &hfdcan1

#elif Holder_PITCH_Confirm_FDCAN== 1
#define Holder_PITCH_CallBack_FDCAN 1
#define Holder_PITCH_Control_FDCAN &hfdcan2

#elif Holder_PITCH_Confirm_FDCAN== 2
#define Holder_PITCH_CallBack_FDCAN 2
#define Holder_PITCH_Control_FDCAN &hfdcan3

#endif

//===============发射机构CAN通信路径选择部分================

//===============摩擦轮电机CAN通信路径选择部分=================
#define Friction_Left_MOTOR_ID 1U      //摩擦轮电机 snail2305 电机 ID 
#define Friction_Right_MOTOR_ID 2U     //摩擦轮电机 snail2305 电机 ID
#define Friction_MOTOR_Speed_duty 30.0f

#define Friction_Confirm_FDCAN 0   //0是can1，1是can2，2是can3

_Static_assert(Friction_Confirm_FDCAN >= 0 && Friction_Confirm_FDCAN <= 2, "Friction_Confirm_FDCAN must be 0, 1, or 2");
#if Friction_Confirm_FDCAN== 0
#define Friction_CallBack_FDCAN 0
#define Friction_Control_FDCAN &hfdcan1

#elif Friction_Confirm_FDCAN== 1
#define Friction_CallBack_FDCAN 1
#define Friction_Control_FDCAN &hfdcan2

#elif Friction_Confirm_FDCAN== 2
#define Friction_CallBack_FDCAN 2
#define Friction_Control_FDCAN &hfdcan3
#endif

//===============拨弹盘CAN通信路径选择部分================
#define Shoot_MOTOR_ID 0x200      //拨弹盘电机 2006 电机 ID 

#define Shoot_Confirm_FDCAN 0   //0是can1，1是can2，2是can3

_Static_assert(Shoot_Confirm_FDCAN >= 0 && Shoot_Confirm_FDCAN <= 2, "Shoot_Confirm_FDCAN must be 0, 1, or 2");
#if Shoot_Confirm_FDCAN== 0
#define Shoot_CallBack_FDCAN 0
#define Shoot_Control_FDCAN &hfdcan1

#elif Shoot_Confirm_FDCAN== 1
#define Shoot_CallBack_FDCAN 1
#define Shoot_Control_FDCAN &hfdcan2

#elif Shoot_Confirm_FDCAN== 2
#define Shoot_CallBack_FDCAN 2
#define Shoot_Control_FDCAN &hfdcan3

#endif





#endif



