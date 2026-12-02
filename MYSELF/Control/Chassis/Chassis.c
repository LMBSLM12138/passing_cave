#include "Chassis.h"


float Gyro_Base_IMU_Yaw = 0.0f;

//此处来修改底盘的参数，根据实际情况修改
ChassisStatus_DataTypeDef Chassis_Basic_Data = { 
    .mode=MODE1_FreeHolder,
    .Chassis_Rx_longth=define_Rx_longth,
    .Chassis_Ry_longth=define_Ry_longth,
    .Chassis_Wheel_longth=define_Wheel_longth
};

void Chassis_solution(PID* Pid_Chassis_Motor,float Rx_speed,float Ry_speed,int16_t turn_speed,int16_t *output_speeds)
{
	float angles_deg[4] = {135.0f, -135.0f, -45.0f, 45.0f};

	for (int i = 0; i < 4; i++) 
    {
        // 1. 将角度转换为弧度
        float theta_rad = angles_deg[i] * M_PI / 180.0f;
        // 2. 计算 sin 和 cos
        float cos_theta = cosf(theta_rad); // 使用 cosf 处理 float
        float sin_theta = sinf(theta_rad); // 使用 sinf 处理 float
        float result= ((Rx_speed - turn_speed * Chassis_Basic_Data.Chassis_Ry_longth) * cos_theta + (Ry_speed + turn_speed * Chassis_Basic_Data.Chassis_Rx_longth) * sin_theta) / Chassis_Basic_Data.Chassis_Wheel_longth;
		result=PID_Calculation(Pid_Chassis_Motor,result,dji3508_fb[Chassis_Confirm_FDCAN][i].speed_rpm);
	    output_speeds[i] = (int16_t)result; 
	}
}

void Chassis_FollowHolder_solution(PID* Pid_Chassis_Motor,PID* Pid_Chassis_FollowHolder,float Rx_speed,float Ry_speed,float ExSpeed, float RealSpeed)
{
    int16_t current_set[4]={0};
    int16_t output_speeds[4]={0};
    for(int i=0;i<4;i++)
    {
        output_speeds[i]=PID_Calculation(Pid_Chassis_FollowHolder,ExSpeed,RealSpeed);
    }
    Chassis_solution(Pid_Chassis_Motor,Rx_speed,Ry_speed,0,current_set);
    for(int i=0;i<4;i++)
    {
        current_set[i]+=output_speeds[i];
    }
    DJ_set_current(Chassis_Control_FDCAN,current_set,Chassis_3508_ID);
}




void Chassis_GyroHolder_ResetBase(void)
{
    Gyro_Base_IMU_Yaw = INS_angle[0];   /* 云台 IMU yaw，单位 rad */
}

static float wrap_pi(float a)
{
    while (a >  M_PI) a -= 2.0f * M_PI;
    while (a < -M_PI) a += 2.0f * M_PI;
    return a;
}

/* ============ 小陀螺行进 ============ */
void Chassis_GyroscopeHolder(PID *Pid_Chassis_Motor,
                             float Rx_speed, float Ry_speed,
                             int16_t turn_speed)
{
    /* 自旋限幅 */
    if (turn_speed >  GYRO_TURN_MAX) turn_speed =  GYRO_TURN_MAX;
    if (turn_speed < -GYRO_TURN_MAX) turn_speed = -GYRO_TURN_MAX;

    /* θ：枪管相对底盘的转角（DM4310，连续多圈 rad） */
    float theta = dm_fb[Holder_YAW_CallBack_FDCAN][GYRO_HOLDER_YAW_MOTOR_ID].position_rad
                  - GYRO_HOLDER_YAW_OFFSET;

    /* Δψ：进入小陀螺后枪管在世界系里转了多少（含你手动加的 YAW 偏移） */
    float dpsi = wrap_pi(INS_angle[0] - Gyro_Base_IMU_Yaw);

    /* φ = θ − Δψ：前进正方向（锁在进入时刻枪管朝向）在底盘系下的相对角 */
    float phi = theta - dpsi;

    /* 摇杆速度（枪管正方向系）→ 底盘系 */
    float c = cosf(phi), s = sinf(phi);
    float new_rx = c * Rx_speed - s * Ry_speed;
    float new_ry = s * Rx_speed + c * Ry_speed;

    int16_t motor_speed[4] = {0};
    Chassis_solution(Pid_Chassis_Motor, new_rx, new_ry, turn_speed, motor_speed);
    DJ_set_current(Chassis_Control_FDCAN, motor_speed, Chassis_3508_ID);
}
