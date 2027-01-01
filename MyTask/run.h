#ifndef __RUN_H__
#define __RUN_H__

#include "CANDrive.h"
#include "PID_old.h"
#include "motorEx.h"
#include "RobStride2.h"


#pragma pack(push, 1)
//TODO:与上位机通信的数据包

#pragma pack(pop)
typedef struct{
    float offset;
    float torque;
    float angle;
    float omega;
    float kp;
    float kd;
} RobStrideControl_t;

typedef struct 
{
    Motor2006Ex_t gimbal;
    RobStride_t left_arm[2];
    RobStride_t right_arm[2];
} RobotArm_t;


void MotorInit(void);
void MotorControlTask(void *pvParameters);

#endif