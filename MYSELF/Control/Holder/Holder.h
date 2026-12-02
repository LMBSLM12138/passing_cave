#ifndef __HOLDER_H
#define __HOLDER_H    

#include "Define.h"
enum Holder_Mode
{
    MODE1_Auto_aim,
    MODE2_Remote_control,
    MODE3_Below
};


typedef struct
{
    enum Holder_Mode mode;    
} HolderStatus_DataTypeDef;


#endif