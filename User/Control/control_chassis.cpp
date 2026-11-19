#include "control_chassis.h"
#include <math.h>

static Chassis_Motors *chassis_motors = nullptr;
static CAN_HandleTypeDef *chassis_can = nullptr;
static Chassis_Config chassis_config;
static Chassis_State chassis_state;
static bool config_valid;

static bool Finite(float value) { return value == value && value >= -3.4e38f && value <= 3.4e38f; }

void Chassis_InverseKinematics(float vx, float vy, float radius_m, float omega[CHASSIS_WHEEL_COUNT])
{
    // 标准X型45度麦轮；逻辑轮速的安装反向在调用处单独乘。
    if (!Finite(radius_m) || radius_m <= 0.0f || !Finite(vx) || !Finite(vy))
    {
        for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) omega[i] = 0.0f;
        return;
    }
    omega[CHASSIS_RF] = (vx + vy) / radius_m;
    omega[CHASSIS_LF] = (vx - vy) / radius_m;
    omega[CHASSIS_RR] = (vx - vy) / radius_m;
    omega[CHASSIS_LR] = (vx + vy) / radius_m;
}

void Chassis_Init(Chassis_Motors &motors, CAN_HandleTypeDef &can, const Chassis_Config &config)
{
    chassis_motors = &motors;
    chassis_can = &can;
    chassis_config = config;
    chassis_state = Chassis_State();
    config_valid = Finite(config.wheel_radius_m) && config.wheel_radius_m > 0.0f &&
                   Finite(config.speed_max_m_s) && config.speed_max_m_s > 0.0f &&
                   Finite(config.accel_max_m_s2) && config.accel_max_m_s2 > 0.0f &&
                   config.feedback_timeout_ms > 0U;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        config_valid = config_valid && (config.direction[i] == 1.0f || config.direction[i] == -1.0f);
        motors.wheel[i].Stop();
    }
}

static void StopAll()
{
    chassis_state.vx_m_s = chassis_state.vy_m_s = 0.0f;
    chassis_state.running = 0U;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        chassis_state.target_omega_rad_s[i] = 0.0f;
        chassis_motors->wheel[i].Stop();
    }
}

void Chassis_Update(const Chassis_Command &command, uint32_t now_ms, float dt_s)
{
    if (chassis_motors == nullptr || chassis_can == nullptr) return;
    Struct_Motor_DJI_C620_Feedback feedback[CHASSIS_WHEEL_COUNT];
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
        chassis_motors->wheel[i].GetSnapshot(feedback[i]);
    // 快照可能包含比App传入的now_ms更晚到达的中断反馈，重新取时间避免无符号下溢。
    now_ms = HAL_GetTick();
    chassis_state.feedback_missing_mask = 0U;
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
        if (!feedback[i].has_feedback || (uint32_t)(now_ms - feedback[i].last_rx_ms) >= chassis_config.feedback_timeout_ms)
            chassis_state.feedback_missing_mask |= (uint8_t)(1U << i);
    bool healthy = config_valid && chassis_state.feedback_missing_mask == 0U &&
                   Finite(command.vx_m_s) && Finite(command.vy_m_s) &&
                   Finite(dt_s) && dt_s > 0.0f && dt_s <= 0.020f;// 20ms周期，超过20ms就认为是调度异常
    if (!healthy)
    {
        chassis_state.ready = 0U;
        if (command.enabled || chassis_state.running) chassis_state.fault_latched = 1U;
    }
    if (healthy && !command.enabled && command.reset_requested &&
        command.vx_m_s == 0.0f && command.vy_m_s == 0.0f)
    {
        chassis_state.fault_latched = 0U;
        chassis_state.ready = 1U;
    }
    if (!healthy || !command.enabled || !chassis_state.ready || chassis_state.fault_latched)
        StopAll();
    else
    {
        float vx = command.vx_m_s, vy = command.vy_m_s;
        float magnitude = sqrtf(vx * vx + vy * vy);
        if (!Finite(magnitude)) { vx = vy = 0.0f; }
        else if (magnitude > chassis_config.speed_max_m_s)
        {
            float scale = chassis_config.speed_max_m_s / magnitude;
            vx *= scale; vy *= scale;
        }
        float dx = vx - chassis_state.vx_m_s, dy = vy - chassis_state.vy_m_s;
        float change = sqrtf(dx * dx + dy * dy);
        float max_change = chassis_config.accel_max_m_s2 * dt_s;
        if (change > max_change) { dx *= max_change / change; dy *= max_change / change; }
        chassis_state.vx_m_s += dx;
        chassis_state.vy_m_s += dy;
        Chassis_InverseKinematics(chassis_state.vx_m_s, chassis_state.vy_m_s,
                                 chassis_config.wheel_radius_m, chassis_state.target_omega_rad_s);
        for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
        {
            Class_Motor_DJI_C620 &motor = chassis_motors->wheel[i];
            chassis_state.target_omega_rad_s[i] *= chassis_config.direction[i];
            motor.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
            motor.Set_Target_Omega(chassis_state.target_omega_rad_s[i]);
            motor.PID_Omega.Set_D_T(dt_s);
            motor.TIM_Calculate_PeriodElapsedCallback(); // PID -> A限幅 -> 填自己的两个字节
        }
        chassis_state.running = 1U;
    }
    // 唯一发送点：四个槽位全部更新后才发送。停机时也周期发送全零电流帧。
    chassis_state.last_send_status = DJI_C620_SendGroup_1_4(chassis_can);
    if (chassis_state.last_send_status != HAL_OK)
    {
        chassis_state.fault_latched = 1U;
        chassis_state.ready = 0U;
        StopAll(); // RAM立刻清零，下周期再尝试发送零帧；故障总线不保证能收到。
    }
}

const Chassis_State &Chassis_GetState() { return chassis_state; }
