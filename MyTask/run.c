#include "cmsis_os.h"
#include "run.h"

#define ARM_MOTOR_NUM 2
#define DEG_TO_RAD 3.1415926/180.0f

RobotArm_t robot_arm = 
{
    .gimbal = {
        .hcan = &hcan1,
        .ID = 0x01,
        .pos_pid = {
            .Kp = 0.0f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .limit = 0.0f,
            .error_now = 0.0f,
            .error_last = 0.0f,
            .error_inter = 0.0f,
            .pid_out = 0.0f,
            .output_limit = 1000.0f
        },
        .vel_pid = {
            .Kp = 0.0f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .limit = 0.0f,
            .error_now = 0.0f,
            .error_last = 0.0f,
            .error_inter = 0.0f,
            .pid_out = 0.0f,
            .output_limit = 1000.0f
        }
    }
};

RobStrideControl_t left_arm_control[2] = {  //TODO:此处对PD进行初始化
    {
        .kp = 0.0f,
        .kd = 0.0f
    },
    {
        .kp = 0.0f,
        .kd = 0.0f
    }
};

RobStrideControl_t right_arm_control[2] = {
    {
        .kp = 0.0f,
        .kd = 0.0f
    },
    {
        .kp = 0.0f,
        .kd = 0.0f
    }
};

float gimbal_target_angle = 0.0f;  //云台期望角度

void MotorInit(void)
{
    //ID为1代表大臂，为2代表小臂
    RobStrideInit(&robot_arm.left_arm[0], &hcan1, 0x01, RobStride_EL05);
    RobStrideInit(&robot_arm.left_arm[1], &hcan1, 0x02, RobStride_EL05);
    RobStrideInit(&robot_arm.right_arm[0], &hcan2, 0x01, RobStride_EL05);
    RobStrideInit(&robot_arm.right_arm[1], &hcan2, 0x02, RobStride_EL05);

   
    for(uint8_t j = 0; j < ARM_MOTOR_NUM; j++)
    {
        RobStrideSetMode(&robot_arm.left_arm[j], RobStride_MotionControl);
        vTaskDelay(pdMS_TO_TICKS(200));
        RobStrideSetMode(&robot_arm.right_arm[j], RobStride_MotionControl);
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    for(uint8_t i = 0; i < 2; i++)
    {
        for(uint8_t j = 0; j < ARM_MOTOR_NUM; j++)
        {
            RobStrideEnable(&robot_arm.left_arm[j]);
            vTaskDelay(200);
            RobStrideEnable(&robot_arm.right_arm[j]);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

void MotorControlTask(void *pvParameters)
{
    MotorInit();
   
    for(;;)
    {
        //2006
        PID_Control2(robot_arm.gimbal.motor.Angle_DEG, //Angle_DEG是角度制,后续根据上位机要求考虑更改为弧度制
            robot_arm.gimbal.motor.Angle_DEG + 
            gimbal_target_angle * 4.0f,     //云台同步带传动比为1：4
            &robot_arm.gimbal.pos_pid);
        PID_Control2(robot_arm.gimbal.motor.Speed, 
            robot_arm.gimbal.pos_pid.pid_out,
            &robot_arm.gimbal.vel_pid);

        if(!robot_arm.gimbal.ready)
            MotorSend(robot_arm.gimbal.hcan, robot_arm.gimbal.ID, 0);
        else
            MotorSend(robot_arm.gimbal.hcan, robot_arm.gimbal.ID, (int16_t*)&robot_arm.gimbal.vel_pid.pid_out);
        
      
        //灵足EL05
        for(int i = 0; i < ARM_MOTOR_NUM; i++)
        {
            RobStrideMotionControl(&robot_arm.left_arm[i], 
                left_arm_control[i].torque, 
                left_arm_control[i].angle, 
                left_arm_control[i].omega, 
                left_arm_control[i].kp, 
                left_arm_control[i].kd);
            RobStrideMotionControl(&robot_arm.right_arm[i], 
                right_arm_control[i].torque, 
                right_arm_control[i].angle, 
                right_arm_control[i].omega, 
                right_arm_control[i].kp, 
                right_arm_control[i].kd);    
        }
        vTaskDelay(pdMS_TO_TICKS(8));
    }
}

