#ifndef __SHOOT_H
#define __SHOOT_H    

#include "Define.h"
#include "DJ_dri.h"
enum Shoot_Mode
{
    MODE1_Fire,
    MODE2_Stop,
    MODE3_Close,
};


typedef struct
{
    enum Shoot_Mode mode;    
} ShootStatus_DataTypeDef;

void Shoot_Fire(float Shoot_Speed);
void Shoot_Stop(void);
void Shoot_Close(void);

#endif