#ifndef __CHASSIS_H
#define __CHASSIS_H    

#include "PID.h"
#include "DJ_dri.h"
#include "Define.h"
#include "bmi088.h"

enum Chassis_Mode
{
    MODE1_FreeHolder,
    MODE2_FollowHolder,
    MODE3_GyroscopeHolder
};


typedef struct
{
    enum Chassis_Mode mode;
    float Chassis_Rx_longth;  //底盘的X轴半径，单位：米
    float Chassis_Ry_longth;  //底盘的Y轴半径，单位：米
    float Chassis_Wheel_longth; //轮子的半径，单位：米
} ChassisStatus_DataTypeDef;

extern ChassisStatus_DataTypeDef Chassis_Basic_Data;
extern PID Chassis_FollowHolder_pid;








/* ============ 进入小陀螺时刻的基准（调用一次） ============ */
extern float Gyro_Base_IMU_Yaw;  /* 进入时刻枪管的世界朝向 ψ_b0 */




void Chassis_solution(PID* Pid_Chassis_Motor,float Rx_speed,float Ry_speed,int16_t turn_speed,int16_t *output_speeds);
void Chassis_FollowHolder_solution(PID* Pid_Chassis_Motor,PID* Pid_Chassis_FollowHolder,float Rx_speed,float Ry_speed,float ExSpeed, float RealSpeed);
void Chassis_GyroscopeHolder(PID *Pid_Chassis_Motor,float Rx_speed, float Ry_speed,int16_t turn_speed);


#endif



