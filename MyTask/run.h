#ifndef __RUN_H__
#define __RUN_H__

#include "CANDrive.h"
#include "PID_old.h"
#include "motorEx.h"
#include "RobStride2.h"


#pragma pack(push, 1)

typedef struct{
    uint8_t header; //0xAA
    uint8_t cmd;    //0x00:控制包标识
    float gimbal_rad;
    float left_arm_rad[2];
    float right_arm_rad[2];
    uint16_t checksum; // 5 个 float 的 20 字节累加和，小端，不含帧头和帧尾
    uint8_t tail;   //0x55
} TargetPacket_t;

typedef struct{
    uint8_t header; //0xAA
    uint8_t cmd;    //0x01:状态包标识
    float gimbal_rad;
    float left_arm_rad[2];
    float right_arm_rad[2];
    uint16_t checksum; // 5 个 float 的 20 字节累加和，小端，不含帧头和帧尾
    uint8_t tail;   //0x55
} StatePacket_t;

#pragma pack(pop)

typedef struct{
    float offset;
    float torque;
    float rad;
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


extern volatile uint8_t usb_recv_timeout_flag;


void MotorInit(void);
void MotorControlTask(void *pvParameters);
void MotorRecvTask(void *pvParameters);
void MotorSendTask(void *pvParameters);

#endif
