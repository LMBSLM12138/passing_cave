#include "Remote_Logic.h"
#include "Shoot.h"
#include <string.h>


void Remote_Chassis_Control(ChassisStatus_DataTypeDef Chassis_Status_Data)
{
    
    switch (Chassis_Status_Data.mode)
    {
    case MODE1_FreeHolder:
        int16_t Chassis_current_set[4]={0};
        DJ_set_current(Chassis_Control_FDCAN,Chassis_current_set,Chassis_3508_ID);
        break;
    case MODE2_FollowHolder:
        //Chassis_FollowHolder_solution();
        break;
    case MODE3_GyroscopeHolder:
        //Chassis_GyroscopeHolder();
        break;
    default:
        break;
    }
}

void Remote_Holder_Control(void)
{

}

void Remote_Shoot_Control(ShootStatus_DataTypeDef Shoot_Status_Data)
{
    switch (Shoot_Status_Data.mode)
    {
    case MODE1_Fire:
        //Shoot_Fire(float Shoot_Speed);
        break;
    case MODE2_Stop:
        //Shoot_Stop(void);
        break;
    case MODE3_Close:
        //Shoot_Close(void);
        break;
    default:
        break;
    }
}
