#ifndef __PID_H
#define __PID_H    


#include "Define.h"


typedef struct {
	float Kp;
	float Ki;
	float Kd;
	float Last_error;
	float integration;
}PID;
float PID_Calculation(PID* pid, float ExSpeed, float RealSpeed);

#endif
