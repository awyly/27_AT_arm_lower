#include "cmsis_os.h"
#include "run.h"

#define ARM_MOTOR_NUM 2
#define DEG_TO_RAD 3.1415926/180.0f
#define RAD_TO_DEG 180.0f/3.1415926

RobotArm_t robot_arm = 
{
    .gimbal = {
        .hcan = &hcan1,
        .ID = 0x03,
        .pos_pid = {
            .Kp = 1.5f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .limit = 0.0f,
            .error_now = 0.0f,
            .error_last = 0.0f,
            .error_inter = 0.0f,
            .pid_out = 0.0f,
            .output_limit = 10000.0f
        },
        // M2006 实测值（1 ms 周期，转子 ±200 rpm）。积分限幅 8000 对应 I 项 ±400。
        .vel_pid = {
            .Kp = 3.5f,
            .Ki = 0.05f,
            .Kd = 0.0f,
            .limit = 8000.0f,
            .error_now = 0.0f,
            .error_last = 0.0f,
            .error_inter = 0.0f,
            .pid_out = 0.0f,
            .output_limit = 4000.0f
        }
    }
};

RobStrideControl_t left_arm_control[2] = {  //上位机发送数据做限幅，对于左臂(同步带)，小臂期望正方向角度不得超过0.8弧度，负方向不允许，为0
    {
        .kp = 15.0f,     //大臂
        .kd = 1.0f,
        .offset = 1.00f
    },
    {   
        .kp = 35.0f,    //小臂      
        .kd = 1.4f,
        .offset = 3.60f
    }
};

RobStrideControl_t right_arm_control[2] = {
    {
        .kp = 0.0f,
        .kd = 0.0f,
    },
    {
        .kp = 0.0f,
        .kd = 0.0f
    }
};

float gimbal_target_angle = 0.0f;  //云台期望角度

int16_t gimbal_current[4] = {0};
int16_t stop_current[4] = {0};

float cur_angle;

void MotorInit(void)
{
    //ID为1代表大臂，为2代表小臂
    for (uint8_t i = 0; i < ARM_MOTOR_NUM; i++)
    {
        RobStrideInit(&robot_arm.left_arm[i], &hcan1, 0x01 + i, RobStride_EL05);
        RobStrideInit(&robot_arm.right_arm[i], &hcan2, 0x01 + i, RobStride_EL05);
    }
   
    for (uint8_t j = 0; j < ARM_MOTOR_NUM; j++)
    {
        RobStrideSetMode(&robot_arm.left_arm[j], RobStride_MotionControl);
        vTaskDelay(pdMS_TO_TICKS(200));
        RobStrideSetMode(&robot_arm.right_arm[j], RobStride_MotionControl);
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    for (uint8_t i = 0; i < 2; i++)
    {
        for (uint8_t j = 0; j < ARM_MOTOR_NUM; j++)
        {
            RobStrideEnable(&robot_arm.left_arm[j]);
            vTaskDelay(pdMS_TO_TICKS(200));
            RobStrideEnable(&robot_arm.right_arm[j]);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

void MotorControlTask(void *pvParameters)
{
    MotorInit();
    TickType_t last_wake_time = xTaskGetTickCount();
    for(;;)
    {
        // cur_angle = robot_arm.gimbal.actual_pos * 0.0439453125f / 144.0f; //36*4=144:云台同步带传动比为4:1,2006减速箱36:1的减速比
       cur_angle = robot_arm.left_arm[0].state.rad - left_arm_control[0].offset;
        //2006
        // PID_Control2(robot_arm.gimbal.motor.Angle_DEG, //Angle_DEG是角度制,后续根据上位机要求考虑更改为弧度制
        //     robot_arm.gimbal.offset * 0.0439453125f + 
        //     gimbal_target_angle * 144.0f,    
        //     &robot_arm.gimbal.pos_pid);
        // PID_Control2(robot_arm.gimbal.motor.Speed, 
        //     robot_arm.gimbal.pos_pid.pid_out,
        //     &robot_arm.gimbal.vel_pid);
        // if (cur_angle > 30.0f)   exp_speed = -200.0f;
        // else if (cur_angle < -30.0f) exp_speed = 200.0f;
        
        // PID_Control2(
        //     robot_arm.gimbal.motor.Speed, 
        //     exp_speed,
        //     &robot_arm.gimbal.vel_pid);
        // gimbal_current[2] = (int16_t)robot_arm.gimbal.vel_pid.pid_out;

        // if (!robot_arm.gimbal.ready)
        //     MotorSend(robot_arm.gimbal.hcan, 0x200, stop_current);
        // else
        //     MotorSend(robot_arm.gimbal.hcan, 0x200, gimbal_current);
        // vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(1));
      
        //灵足EL05
       
            RobStrideMotionControl(
                &robot_arm.left_arm[0],
                left_arm_control[0].torque,
                left_arm_control[0].angle + left_arm_control[0].offset,
                left_arm_control[0].omega,
                left_arm_control[0].kp,
                left_arm_control[0].kd);
            RobStrideMotionControl(
                &robot_arm.left_arm[1],
                left_arm_control[1].torque,
                left_arm_control[1].angle + left_arm_control[1].offset - (robot_arm.left_arm[0].state.rad - left_arm_control[0].offset),
                left_arm_control[1].omega,
                left_arm_control[1].kp,
                left_arm_control[1].kd);
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(1));

            RobStrideMotionControl(
                &robot_arm.right_arm[0],
                right_arm_control[0].torque,
                right_arm_control[0].angle + right_arm_control[0].offset,
                right_arm_control[0].omega,
                right_arm_control[0].kp,
                right_arm_control[0].kd);
            RobStrideMotionControl(
                &robot_arm.right_arm[1],
                right_arm_control[1].torque,
                right_arm_control[1].angle + right_arm_control[1].offset,
                right_arm_control[1].omega,
                right_arm_control[1].kp,
                right_arm_control[1].kd);
           
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(1));
        
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        uint8_t buffer[8];
        uint32_t ID = CAN_Receive_DataFrame(hcan, buffer);
                // M2006 电机
        uint8_t motor_2006_id = ID - 0x200;
        uint8_t robostride_id = (ID >> 8) & 0xFF;
        if (motor_2006_id == 0x03)
        {
            Motor2006Recv(&robot_arm.gimbal, hcan, motor_2006_id, buffer);
        }
        if (robostride_id == 0x01 || robostride_id == 0x02)
        {
            RobStrideRecv_Handle(&robot_arm.left_arm[robostride_id - 1], hcan, ID, buffer);
        }
    }     
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN2)
    {
        uint8_t buffer[8];
        uint32_t ID = CAN_Receive_DataFrame(hcan, buffer);   
        uint8_t robostride_id = (ID >> 8) & 0xFF;
        if (robostride_id == 0x01 || robostride_id == 0x02)
        {
            RobStrideRecv_Handle(&robot_arm.right_arm[robostride_id - 1], hcan, ID, buffer);
        }
    }
}
