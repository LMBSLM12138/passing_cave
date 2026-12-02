#include "Shoot.h"

void Shoot_Fire(float Shoot_Speed)
{
    DJ_set_snail2305(Friction_Control_FDCAN,CAN_SET_DUTY,Friction_MOTOR_Speed_duty,Friction_Left_MOTOR_ID);
    DJ_set_snail2305(Friction_Control_FDCAN,CAN_SET_DUTY,Friction_MOTOR_Speed_duty,Friction_Right_MOTOR_ID);
    int16_t current_set[4]={Shoot_Speed};
    DJ_set_current(Shoot_Control_FDCAN,current_set,Shoot_MOTOR_ID);
}

void Shoot_Stop(void)
{
    DJ_set_snail2305(Friction_Control_FDCAN,CAN_SET_DUTY,Friction_MOTOR_Speed_duty,Friction_Left_MOTOR_ID);
    DJ_set_snail2305(Friction_Control_FDCAN,CAN_SET_DUTY,Friction_MOTOR_Speed_duty,Friction_Right_MOTOR_ID);
    int16_t current_set[4]={0};
    DJ_set_current(Shoot_Control_FDCAN,current_set,Shoot_MOTOR_ID);
}

void Shoot_Close(void)
{
    DJ_set_snail2305(Friction_Control_FDCAN,CAN_SET_DUTY,0.0f,Friction_Left_MOTOR_ID);
    DJ_set_snail2305(Friction_Control_FDCAN,CAN_SET_DUTY,0.0f,Friction_Right_MOTOR_ID);
    int16_t current_set[4]={0};
    DJ_set_current(Shoot_Control_FDCAN,current_set,Shoot_MOTOR_ID);
}