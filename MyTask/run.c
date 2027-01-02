#include "cmsis_os.h"
#include "run.h"
#include "usb_trans.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define ARM_MOTOR_NUM 2
#define MOTOR_NUM 5
#define RAD_TO_DEG (180.0f / 3.1415926f)
#define DEG_TO_RAD (3.1415926f / 180.0f)
#define M2006_DEG_PER_COUNT (360.0f / 8192.0f)
#define GIMBAL_RATIO (36.0f * 4.0f) // 减速箱和同步带串联，控制与反馈共用同一传动比
#define FOREARM_MAX_RAD 0.75f
#define EL05_DAMPING_KD 1.0f
#define STATE_PERIOD_MS 3
#define REQUIRED_FEEDBACK_COUNT 5

extern USBD_HandleTypeDef hUsbDeviceFS;
extern uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

RobotArm_t robot_arm = 
{
    // CAN 中断早于 MotorInit 开启，接收函数会先访问电机的 CAN 句柄。
    .left_arm = {{.hcan = &hcan1}, {.hcan = &hcan1}},
    .right_arm = {{.hcan = &hcan2}, {.hcan = &hcan2}},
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

RobStrideControl_t left_arm_control[2] = {
    {
        .kp = 15.0f,     //大臂 kp 15 kd 1.0
        .kd = 1.0f,
        .offset = 1.00f
    },
    {   
        .kp = 35.0f,    //小臂  kp 35 kd 1.4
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

static SemaphoreHandle_t cdc_recv_semphr;
static TargetPacket_t arm_target;
volatile uint8_t usb_recv_timeout_flag = 0;
volatile uint8_t usb_recv_timeout_count = 0;

// 0 为云台，1、2 为左臂，3、4 为右臂。分开计数，避免单台高频反馈提前放行。
static volatile uint8_t feedback_count[MOTOR_NUM];
static volatile uint8_t motor_init_done;

static void CDC_Recv_Cb(uint8_t *src, uint16_t size)
{
    const TargetPacket_t *packet = (const TargetPacket_t *)src;
    if (size == sizeof(TargetPacket_t) && packet->header == 0xAA && packet->tail == 0x55 && packet->cmd == 0x00)
    {
        uint16_t checksum = 0;
        for (uint8_t i = 2; i <= 21; i++)
            checksum += src[i];

        if (checksum == packet->checksum)
        {
            memcpy(&arm_target, src, sizeof(TargetPacket_t));
            xSemaphoreGive(cdc_recv_semphr);
        }
    }
}

void MotorRecvTask(void *pvParameters)
{
    cdc_recv_semphr = xSemaphoreCreateBinary();
    USB_CDC_Init(CDC_Recv_Cb, NULL, NULL);

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        while (!motor_init_done || feedback_count[i] < REQUIRED_FEEDBACK_COUNT)
            vTaskDelay(pdMS_TO_TICKS(1));
    }

    // 丢弃启动期间留下的信号量，只执行就绪后收到的新目标。
    xSemaphoreTake(cdc_recv_semphr, 0);

    TickType_t wait = portMAX_DELAY; // 上位机还没发过目标时，不触发断联保护
    for (;;)
    {
        if (xSemaphoreTake(cdc_recv_semphr, wait) == pdPASS)
        {
            taskENTER_CRITICAL();
            gimbal_target_angle = arm_target.gimbal_rad * RAD_TO_DEG;
            for (uint8_t i = 0; i < ARM_MOTOR_NUM; i++)
            {
                left_arm_control[i].rad = arm_target.left_arm_rad[i];
                right_arm_control[i].rad = arm_target.right_arm_rad[i];
            }
            limit(left_arm_control[1].rad, FOREARM_MAX_RAD, 0.0f);
            limit(right_arm_control[1].rad, FOREARM_MAX_RAD, 0.0f);
            usb_recv_timeout_count = 0;
            usb_recv_timeout_flag = 0;
            taskEXIT_CRITICAL();
            wait = pdMS_TO_TICKS(100);
        }
        else
        {
            // 连续超时后只锁存一次云台角度，避免目标随外力移动。
            taskENTER_CRITICAL();
            usb_recv_timeout_count++;
            if (usb_recv_timeout_count > 5)
            {
                gimbal_target_angle = robot_arm.gimbal.actual_pos * M2006_DEG_PER_COUNT / GIMBAL_RATIO;
                for (uint8_t i = 0; i < ARM_MOTOR_NUM; i++)
                {
                    left_arm_control[i].kp = 0.0f;
                    left_arm_control[i].kd = EL05_DAMPING_KD;
                    right_arm_control[i].kp = 0.0f;
                    right_arm_control[i].kd = EL05_DAMPING_KD;
                }
                usb_recv_timeout_flag = 1;
                wait = portMAX_DELAY;   //断联后kp,kd不会恢复
            }
            taskEXIT_CRITICAL();
        }
    }
}

void MotorSendTask(void *pvParameters)
{
    StatePacket_t state = {.header = 0xAA, .cmd = 0x01, .tail = 0x55};
    TickType_t last_wake_time = xTaskGetTickCount();
    for(;;)
    {
        // 同一帧内的大臂角度也用于小臂补偿，计算期间避免 CAN 中断改写反馈。
        taskENTER_CRITICAL();
        float motor_deg = robot_arm.gimbal.motor.Angle_DEG - robot_arm.gimbal.offset * M2006_DEG_PER_COUNT;
        state.gimbal_rad = motor_deg * DEG_TO_RAD / GIMBAL_RATIO;
        if (feedback_count[1])
        {
            state.left_arm_rad[0] = robot_arm.left_arm[0].state.rad - left_arm_control[0].offset;
            if (feedback_count[2])
                state.left_arm_rad[1] = robot_arm.left_arm[1].state.rad - left_arm_control[1].offset + state.left_arm_rad[0];
        }
        if (feedback_count[3])
        {
            state.right_arm_rad[0] = robot_arm.right_arm[0].state.rad - right_arm_control[0].offset;
            if (feedback_count[4])
                state.right_arm_rad[1] = robot_arm.right_arm[1].state.rad - right_arm_control[1].offset
                                       + state.right_arm_rad[0];
        }
        taskEXIT_CRITICAL();
        uint16_t checksum = 0;
        for (uint8_t i = 2; i <= 21; i++)
            checksum += ((const uint8_t *)&state)[i];
        state.checksum = checksum;

        // CDC 异步使用发送缓冲区，上一包发送完成后才能覆盖。
        taskENTER_CRITICAL();
        USBD_CDC_HandleTypeDef *cdc = hUsbDeviceFS.pClassData;
        if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && cdc && !cdc->TxState)
        {
            memcpy(UserTxBufferFS, &state, sizeof(StatePacket_t));
            CDC_Transmit_FS(UserTxBufferFS, sizeof(StatePacket_t));
        }
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(STATE_PERIOD_MS));
    }
}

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
    // 使能和设置模式时的反馈不计入启动条件。
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
        feedback_count[i] = 0;
    motor_init_done = 1;
    TickType_t last_wake_time = xTaskGetTickCount();
    for(;;)
    {
        //2006
        PID_Control2(robot_arm.gimbal.motor.Angle_DEG,
            robot_arm.gimbal.offset * M2006_DEG_PER_COUNT + gimbal_target_angle * GIMBAL_RATIO,
            &robot_arm.gimbal.pos_pid);
        PID_Control2(robot_arm.gimbal.motor.Speed,
            robot_arm.gimbal.pos_pid.pid_out,
            &robot_arm.gimbal.vel_pid);
        
        gimbal_current[2] = (int16_t)robot_arm.gimbal.vel_pid.pid_out;

        if (!robot_arm.gimbal.ready)
            MotorSend(robot_arm.gimbal.hcan, 0x200, stop_current);
        else
            MotorSend(robot_arm.gimbal.hcan, 0x200, gimbal_current);
      
        //灵足EL05
        RobStrideMotionControl(
            &robot_arm.left_arm[0],
            left_arm_control[0].torque,
            left_arm_control[0].rad + left_arm_control[0].offset,
            left_arm_control[0].omega,
            left_arm_control[0].kp,
            left_arm_control[0].kd);
        RobStrideMotionControl(
            &robot_arm.left_arm[1],
            left_arm_control[1].torque,
            left_arm_control[1].rad + left_arm_control[1].offset - (robot_arm.left_arm[0].state.rad - left_arm_control[0].offset),
            left_arm_control[1].omega,
            left_arm_control[1].kp,
            left_arm_control[1].kd);
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(1));

        RobStrideMotionControl(
            &robot_arm.right_arm[0],
            right_arm_control[0].torque,
            right_arm_control[0].rad + right_arm_control[0].offset,
            right_arm_control[0].omega,
            right_arm_control[0].kp,
            right_arm_control[0].kd);
        RobStrideMotionControl(
            &robot_arm.right_arm[1],
            right_arm_control[1].torque,
            right_arm_control[1].rad + right_arm_control[1].offset,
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
            if (feedback_count[0] < REQUIRED_FEEDBACK_COUNT)
                feedback_count[0]++;
        }
        if (robostride_id == 0x01 || robostride_id == 0x02)
        {
            RobStrideRecv_Handle(&robot_arm.left_arm[robostride_id - 1], hcan, ID, buffer);
            if (feedback_count[robostride_id] < REQUIRED_FEEDBACK_COUNT)
                feedback_count[robostride_id]++;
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
            if (feedback_count[robostride_id + 2] < REQUIRED_FEEDBACK_COUNT)
                feedback_count[robostride_id + 2]++;
        }
    }
}
