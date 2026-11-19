#ifndef CONTROL_CHASSIS_H
#define CONTROL_CHASSIS_H
#include "device_motor_dji.h"

enum Chassis_Wheel { CHASSIS_RF, CHASSIS_LF, CHASSIS_RR, CHASSIS_LR, CHASSIS_WHEEL_COUNT };
struct Chassis_Motors { Class_Motor_DJI_C620 wheel[CHASSIS_WHEEL_COUNT]; };
struct Chassis_Command
{
    float vx_m_s; // 车头方向为正
    float vy_m_s; // 车左方向为正；本练习不开放旋转
    uint8_t enabled;
    uint8_t reset_requested; // 安全挡且摇杆回中，允许重新准备
};
struct Chassis_Config
{
    float wheel_radius_m;
    float direction[CHASSIS_WHEEL_COUNT]; // 机械安装方向，必须为+1/-1
    float speed_max_m_s;
    float accel_max_m_s2;
    uint32_t feedback_timeout_ms;
};
struct Chassis_State
{
    float vx_m_s, vy_m_s; // 限速、斜坡处理之后的速度
    float target_omega_rad_s[CHASSIS_WHEEL_COUNT];
    uint8_t feedback_missing_mask; // bit0..3分别对应右前、左前、右后、左后
    uint8_t ready, running, fault_latched;
    uint8_t last_send_status;
};
void Chassis_Init(Chassis_Motors &motors, CAN_HandleTypeDef &can, const Chassis_Config &config);
/* 纯运动学：四轮顺序RF、LF、RR、LR，输出为轮轴目标角速度。 */
void Chassis_InverseKinematics(float vx, float vy, float radius_m, float omega[CHASSIS_WHEEL_COUNT]);
void Chassis_Update(const Chassis_Command &command, uint32_t now_ms, float dt_s);
const Chassis_State &Chassis_GetState();
#endif
