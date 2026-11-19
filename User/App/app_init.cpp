#include "app_init.h"
#include "app_robot.h"
#include "app_remote.h"
#include "app_config.h"
#include "control_gimbal.h"
#include "control_chassis.h"
#include "device_dr16.h"
#include "device_motor_dm.h"
#include "bsp_drv_uart.h"
#include "bsp_drv_can.h"
#include "usart.h"
#include "can.h"

/* 对象只定义一次；接收回调和Control操作同一台设备。 */
static Class_DR16 remote;
#if APP_LAB_TARGET == APP_LAB_CHASSIS
static Chassis_Motors chassis_motors;
#else
static Class_Motor_DM_Normal yaw_motor;
#endif

static void Remote_RxCallback(uint8_t *data, uint16_t length)//串口接收的中断回调函数在这里声明
{
    remote.UART_RxCpltCallback(data, length, HAL_GetTick());
}

#if APP_LAB_TARGET == APP_LAB_CHASSIS
static void Chassis_CAN_RxCallback(Struct_CAN_Rx_Buffer *frame)
{
    if (frame->Header.IDE != CAN_ID_STD || frame->Header.RTR != CAN_RTR_DATA ||
        frame->Header.DLC != 8U || frame->Header.StdId < 0x201U || frame->Header.StdId > 0x204U) return;
    unsigned index = frame->Header.StdId - 0x201U;
    chassis_motors.wheel[index].CAN_RxCpltCallback(frame->Data);
}

static void Chassis_Devices_Init()
{
    const Enum_Motor_DJI_ID ids[CHASSIS_WHEEL_COUNT] = {
        Motor_DJI_ID_0x201, Motor_DJI_ID_0x202, Motor_DJI_ID_0x203, Motor_DJI_ID_0x204
    };
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        Class_Motor_DJI_C620 &motor = chassis_motors.wheel[i];
        motor.PID_Omega.Init(APP_CHASSIS_SPEED_KP, APP_CHASSIS_SPEED_KI, 0.0f, 0.0f,
                             0.5f, APP_CHASSIS_CURRENT_MAX_A, APP_ROBOT_PERIOD_MS * 0.001f);
        motor.Init(&APP_CHASSIS_CAN_HANDLE, ids[i], Motor_DJI_Control_Method_OMEGA,
                   APP_CHASSIS_GEARBOX_RATIO, Motor_DJI_Power_Limit_Status_DISABLE,
                   APP_CHASSIS_CURRENT_MAX_A);
    }
    const Chassis_Config config = {
        APP_CHASSIS_WHEEL_RADIUS_M, {-1.0f, 1.0f, -1.0f, 1.0f},
        APP_CHASSIS_SPEED_MAX_M_S, APP_CHASSIS_ACCEL_MAX_M_S2,
        APP_CHASSIS_FEEDBACK_TIMEOUT_MS
    };
    Chassis_Init(chassis_motors, APP_CHASSIS_CAN_HANDLE, config);
}
#else
static void Yaw_CAN_RxCallback(Struct_CAN_Rx_Buffer *frame)
{
    if (frame->Header.IDE == CAN_ID_STD && frame->Header.RTR == CAN_RTR_DATA &&
        frame->Header.StdId == APP_YAW_FEEDBACK_ID && frame->Header.DLC == 8U)
        yaw_motor.CAN_RxCpltCallback(frame->Data);
}
#endif

void App_Init(void)
{
    remote.Init();
    App_Remote_Init(remote);
#if APP_LAB_TARGET == APP_LAB_CHASSIS
    Chassis_Devices_Init();
#else
    yaw_motor.Init(&APP_YAW_CAN_HANDLE, APP_YAW_FEEDBACK_ID, APP_YAW_CONTROL_ID,
                   Motor_DM_Control_Method_NORMAL_MIT,
                   APP_YAW_PMAX, APP_YAW_VMAX, APP_YAW_TMAX);
    const Gimbal_Config yaw_config = {
        APP_YAW_KP, APP_YAW_KD, APP_YAW_RATE_MAX_RAD_S, APP_YAW_TRAVEL_RAD,
        APP_YAW_FEEDBACK_TIMEOUT_MS, APP_YAW_ENABLE_TIMEOUT_MS
    };
    Gimbal_Init(yaw_motor, yaw_config);
#endif
    App_Robot_Init(HAL_GetTick());

    /* 先准备对象、依赖和回调，再开启可能立刻产生中断的接收。 */
#if APP_LAB_TARGET == APP_LAB_CHASSIS
    const uint16_t feedback_ids[] = {0x201U, 0x202U, 0x203U, 0x204U};
    CAN_Init_With_Filters(&APP_CHASSIS_CAN_HANDLE, Chassis_CAN_RxCallback, feedback_ids, 4U);
#else
    const uint16_t feedback_ids[] = { APP_YAW_FEEDBACK_ID };
    CAN_Init_With_Filters(&APP_YAW_CAN_HANDLE, Yaw_CAN_RxCallback, feedback_ids, 1U);
#endif
    UART_Init(&huart3, Remote_RxCallback, DR16_RX_BUFFER_LENGTH);
}
