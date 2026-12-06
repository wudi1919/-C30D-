//
// Created by Ken on 2026/11/5.
//

#include "Chassis_Control.h"
#include "HW_Config.h"
#include "MecSolve.h"
#include "Motor_Control.h"
#include "Encoder.h"
#include "PID_Calculator.h"
#include "EulerAnglesSolve.h"
#include <math.h>

/* ---- 速度环反馈参数（按你的实际硬件校准）----------------------------------
 * ENC_CPR   : 编码器每输出轴一圈的实际计数（实测：手转 10 圈 = 2600 → 260）
 * ENC_RAW_MOD: 定时器计数器回绕周期 = ARR + 1 = 1040（编码器模式硬件回绕）
 * CONTROL_DT: 控制周期(秒)，和 CubeMX 里 TIM6 节拍一致（Period=999 → 1kHz → 1ms）
 * 方向标定 : 若某个轮子 PID 越调越猛（编码器方向与目标相反），
 *            对调该轮编码器两根信号线，或对 delta 取反。
 * --------------------------------------------------------------------------*/
/* omega 指令单位统一为“车轮等效 RPM”：
 * 车体角速度(rad/s) = RPM × R / (K × 9.549)，即 1 RPM ≈ 0.0251 rad/s */
#define OMEGA_RPM_TO_RAD_S (R_wheel / (K_chassis * RAD_S_TO_RPM))

#define ENC_CPR     260u
#define ENC_RAW_MOD 1040u
#define TIM6_TICK_S 0.001f
#define SPEED_LPF_ALPHA 0.3f   // 一阶低通系数：0~1，越小越平滑、越大越跟手（10ms 周期下 0.3 ≈ τ 33ms）

Chassis_State Chassis_ST = {0};                  // 底盘目标速度（蓝牙 AA 帧写入 Vx/Vy/omega）

static uint16_t prev_cnt[Mo_number + 1] = {0};   // 上一控制周期的编码器计数（1 基，下标 1..4）
static float actual_f[Mo_number + 1] = {0};      // 一阶低通滤波后的实际转速（1 基，下标 1..4）
static uint8_t speed_update_ready = 0;           // 1=有新测速结果，轮速 PID 只在此节拍计算

static PID_Data spin_rate_pid;                   // 小陀螺自转角速度闭环（补偿麦轮打滑）
static uint8_t  spin_rate_inited = 0;

/**
 * @brief  速度反馈：读 4 路编码器，算实际转速写进 Mo_PID[i].Actual
 * @note   每个控制周期（1ms）调用一次，先更新 Actual 再跑 Chassis_Driver 里的 PID
 */

/* 编码器方向标定（下标 1..4 = 电机 1..4）：
 *  +1 = 计数方向与目标同号；-1 = 反向（右轮镜像安装，需取反）。
 *  新板映射：1->TIM2(PA15/PB3)  2->TIM3(PB4/PB5)  3->TIM4(PB6/PB7)  4->TIM5(PA0/PA1)
 *  下表为上一版车的实测值，换板后必须重新标定：
 *    架空后逐个电机发 ccw、40%、150ms，看串口 CNT 增减，再定 ±1。
 */
static const int8_t enc_dir[Mo_number + 1] = {0, +1, +1, +1, +1};//编码器方向（2、4 号随电机极性一起翻转）

void Chassis_Speed_Feedback(uint32_t elapsed_ticks) {
    if (elapsed_ticks == 0U) return;
    const float elapsed_s = (float)elapsed_ticks * TIM6_TICK_S;

    for (int i = 1; i <=Mo_number; i++) {
        uint16_t cnt   = Encoder_Read(i);
        int32_t  delta = (int32_t)cnt - (int32_t)prev_cnt[i];

        // 定时器按 ARR=1039 回绕（周期 1040），与每圈计数 260 不同，按 1040 解回绕
        if (delta >  (int32_t)(ENC_RAW_MOD / 2)) delta -= ENC_RAW_MOD;
        if (delta < -(int32_t)(ENC_RAW_MOD / 2)) delta += ENC_RAW_MOD;

        prev_cnt[i] = cnt;

        // 计数增量 → 转速 RPM：RPM = (增量 / 每圈计数) * (60 / 周期秒)
        // 方向标定：反向的电机对 delta 取反，使 Actual 与 Target 同号，PID 才能收敛
        float rpm = (float)(delta * enc_dir[i]) / ENC_CPR * (60.0f / elapsed_s);

        // 一阶低通：Y += α(X - Y)，抹平量化噪声残差（α 越大越跟手、越小越平滑）
        actual_f[i] += SPEED_LPF_ALPHA * (rpm - actual_f[i]);
        Mo_PID[i].Actual = actual_f[i];

    }
    speed_update_ready = 1;   // 通知 Chassis_Driver：本轮有新测速，可以跑轮速 PID
}

/* ---- 航向环（角度闭环）-----------------------------------------------------
 * 结构：
 *   1) 目标航向 = 指令角速度对时间积分；
 *   2) PID 目标 = 目标航向，PID 实际 = 欧拉角 yaw；
 *   3) PID 输出直接作为底盘控制算法的 omega（MecSolve 输入）。
 * 坐标系：+ω 指令对应实车逆时针(CCW)，与 Fusion 的 NWU yaw 同向
 *         （q=左转=CCW，yaw 增大）。
 * 启动：上电 3.5s 内 9 轴 AHRS 还在收敛，不做角度闭环，只给前馈。
 * --------------------------------------------------------------------------*/
#define PI_F          3.14159265358979f
#define RAD_TO_DEG_F  (180.0f / PI_F)
#define OMEGA_DT_S    0.01f      // Chassis_Driver 调用周期 10ms
#define OMEGA_GUARD   350u       // 3.5s 启动静默（10ms 周期计数）
/* 上电默认模式（0=开环 1=航向闭环 2=小陀螺），串口 'c' / 长按 PE0 可随时循环切换 */

static float    yaw_target_deg = 0.0f;   // 目标航向(°，顺时针为正)
static float    yaw_gyro_deg   = 0.0f;   // 陀螺积分航向(°)，闭环反馈用它，抗电机磁场干扰
static uint8_t  yaw_gyro_inited = 0;
static uint16_t omega_guard = 0;
static PID_Data omega_pid;
static uint8_t  omega_pid_inited = 0;
static uint8_t  yaw_loop_en = 0;     // 1=航向闭环，0=开环（上电默认开环）
static uint8_t  spin_en     = 0;     // 1=世界系小陀螺开启（上电默认关闭）
static float    spin_yaw_ref = 0.0f; // 开启小陀螺时锁存的世界系参考航向

static float wrap180f(float a) {
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void Chassis_ResetOmegaPID(void) {
    omega_pid.ErrorInt = 0.0f;
    omega_pid.Error0   = 0.0f;
    omega_pid.Error1   = 0.0f;
    omega_pid.Out      = 0.0f;
}

/* 所有模式共用：维护陀螺积分航向 + 启动静默计时 */
static void Chassis_Gyro_Update(void) {
    /* 航向反馈用陀螺 Z 轴积分（20ms 更新的 yaw_rate，按 10ms 周期零阶保持积分）。
     * 不用 Fusion 的磁力计 yaw：电机电流会让磁力计偏几十度，闭环会剧烈震荡。 */
    if (!yaw_gyro_inited) {
        yaw_gyro_deg   = Euler.yaw;
        yaw_gyro_inited = 1;
    }
    yaw_gyro_deg = wrap180f(yaw_gyro_deg + Euler.yaw_rate * OMEGA_DT_S);
    if (omega_guard < OMEGA_GUARD) omega_guard++;
}

/**
 * @brief 航向闭环：目标航向(角速度积分) 与 yaw 做 PID，输出底盘 omega
 * @param omega_cmd_rad_s 指令角速度(rad/s，+ 为实车逆时针)
 * @return 底盘角速度(rad/s)，由 Chassis_Driver 解算到四轮
 */
float Chassis_Omega_Loop(float omega_cmd_rad_s, uint8_t chassis_active) {
    if (!omega_pid_inited) {
        // 误差单位：度；输出单位：rad/s。先给保守值，实车再整定
        PID_config(&omega_pid, 0.05f, 0.01f, 0.0f, 2.0f, 200.0f);
        omega_pid_inited = 1;
    }

    // AHRS 启动收敛期：目标航向跟随当前值，不积分、不闭环
    if (omega_guard < OMEGA_GUARD) {
        yaw_target_deg = yaw_gyro_deg;
        Chassis_ResetOmegaPID();
        return omega_cmd_rad_s;
    }

    // 完全停车（无平移、无转向）：目标跟随当前值，输出 0
    if (!chassis_active) {
        yaw_target_deg = yaw_gyro_deg;
        Chassis_ResetOmegaPID();
        return 0.0f;
    }

    // 1) 有转向指令时才积分目标航向；纯平移时保持航向不变
    if (fabsf(omega_cmd_rad_s) >= 0.001f) {
        yaw_target_deg = wrap180f(yaw_target_deg + omega_cmd_rad_s * RAD_TO_DEG_F * OMEGA_DT_S);
    }

    float yaw_now = yaw_gyro_deg;                     // 当前航向，逆时针为正（陀螺积分）

    // 2) PID：目标=目标航向，实际=当前航向
    //    误差必须回绕到 ±180°，否则 yaw 跨 ±180 时误差会瞬间跳 360° 导致振荡
    float err = wrap180f(yaw_target_deg - yaw_now);
    // 航向保持死区：无转向指令且误差小于 1.5° 时不动作，避免 yaw 噪声抖轮子
    if (fabsf(omega_cmd_rad_s) < 0.001f && fabsf(err) < 1.5f) {
        Chassis_ResetOmegaPID();
        return 0.0f;
    }
    omega_pid.Target = yaw_now + err;   // 等价目标，保证 Target-Actual = 回绕后的误差
    omega_pid.Actual = yaw_now;
    PID_Calculator(&omega_pid);

    // 3) 指令前馈 + PID 修正：前馈保证转速精确跟随，PID 只负责消除航向误差
    float out = omega_cmd_rad_s + omega_pid.Out;
    const float lim = 8.0f;
    if (out >  lim) out =  lim;
    if (out < -lim) out = -lim;
    return out;
}

/* 调试用：陀螺积分航向(°)，用于验证航向保持漂移 */
float Chassis_GetYawGyro(void) {
    return yaw_gyro_deg;
}

/* 航向闭环开关：切换时清掉闭环状态，避免积分残留导致跳变 */
void Chassis_SetYawLoop(uint8_t en) {
    yaw_loop_en = en ? 1u : 0u;
    yaw_target_deg = yaw_gyro_inited ? yaw_gyro_deg : Euler.yaw;
    Chassis_ResetOmegaPID();
}

uint8_t Chassis_GetYawLoop(void) {
    return yaw_loop_en;
}

/* 小陀螺开关：开启时锁存当前航向作为世界系参考 */
void Chassis_SetSpin(uint8_t en) {
    spin_en = en ? 1u : 0u;
    spin_yaw_ref = yaw_gyro_inited ? yaw_gyro_deg : Euler.yaw;

    /* 自转速度闭环初始化/复位：切换时清掉积分与历史，避免跳变 */
    if (!spin_rate_inited) {
        PID_config(&spin_rate_pid, 0.8f, 0.2f, 0.0f, 1.0f, 200.0f);
        spin_rate_inited = 1;
    }
    spin_rate_pid.ErrorInt  = 0.0f;
    spin_rate_pid.Error0    = 0.0f;
    spin_rate_pid.Error1    = 0.0f;
    spin_rate_pid.Out       = 0.0f;
    spin_rate_pid.D_Filt    = 0.0f;
    spin_rate_pid.ActualPrev = 0.0f;
}

uint8_t Chassis_GetSpin(void) {
    return spin_en;
}

void Chassis_Omega_SetGains(float kp, float ki, float kd) {
    PID_config(&omega_pid, kp, ki, kd, 2.0f, 200.0f);
    omega_pid_inited = 1;
}

void Chassis_Driver(Chassis_State * Chassis) {
    // AA 帧发来的是 int16 原始值，除以 CMD_SCALE 换回实际 m/s / rad/s
    float vx = Chassis->Vx / CMD_SCALE;
    float vy = Chassis->Vy / CMD_SCALE;
    uint8_t moving = (Chassis->Vx != 0 || Chassis->Vy != 0 || Chassis->omega != 0);
    float vx_solve = vx;              // 送入运动学的车体系速度
    float vy_solve = vy;
    float wz;

    Chassis_Gyro_Update();            // 所有模式都要维护陀螺航向(WG)与启动静默计时

    if (spin_en) {
        /* 世界系小陀螺（优先于航向环）：开启后立即按固定转速自转，
         * Vx/Vy 只负责世界系平移；只有启动静默期内不转。 */
        if (omega_guard >= OMEGA_GUARD) {
            /* 以开启小陀螺时的航向为世界系参考，把 Vx/Vy 从世界系旋回车体系，
             * 再叠加固定自转速度。这样车一边自转，平移方向仍保持在世界系。
             * yaw_gyro 逆时针增大 -> 车体相对世界系转过的角度 ψ = yaw_gyro - spin_yaw_ref，
             * 世界系->车体系：R(-ψ) = [cosψ  sinψ; -sinψ  cosψ]。 */
            float d = (yaw_gyro_deg - spin_yaw_ref) * (PI_F / 180.0f);
            float c = cosf(d);
            float s = sinf(d);
            vx_solve =  c * vx + s * vy;
            vy_solve = -s * vx + c * vy;
            /* 自转速度由 omega 指令大小决定（单位：车轮等效 RPM），
             * 便于边走边转时实时调速；限幅 16~72 RPM，指令为 0 时用默认 48 RPM。
             * 符号决定方向：正=逆时针，负=顺时针。 */
            float spin_rpm = fabsf((float)Chassis->omega);
            if (spin_rpm < 0.5f) spin_rpm = CHASSIS_SPIN_RPM_DEFAULT;
            if (spin_rpm < CHASSIS_SPIN_RPM_MIN) spin_rpm = CHASSIS_SPIN_RPM_MIN;
            if (spin_rpm > CHASSIS_SPIN_RPM_MAX) spin_rpm = CHASSIS_SPIN_RPM_MAX;
            wz = (Chassis->omega < 0) ? -spin_rpm * OMEGA_RPM_TO_RAD_S
                                      :  spin_rpm * OMEGA_RPM_TO_RAD_S;

            /* 自转速度闭环：麦轮原地自转时滚子会侧向打滑（实测约 40%），
             * 纯运动学给出的 wz 达不到指令转速。用陀螺 Z 轴角速度做反馈，
             * PID 输出直接叠加到 wz，自动补足打滑量。 */
            spin_rate_pid.Target = wz;
            spin_rate_pid.Actual = Euler.yaw_rate * (PI_F / 180.0f);   // °/s -> rad/s
            PID_Calculator(&spin_rate_pid);
            wz += spin_rate_pid.Out;
            if (wz >  3.0f) wz =  3.0f;
            if (wz < -3.0f) wz = -3.0f;
        } else {
            wz = 0.0f;
        }
    } else if (yaw_loop_en) {
        wz = Chassis_Omega_Loop((float)Chassis->omega * OMEGA_RPM_TO_RAD_S, moving);
    } else {
        // 开环：指令单位为车轮等效 RPM，换算成车体 rad/s
        wz = (float)Chassis->omega * OMEGA_RPM_TO_RAD_S;
    }

    float rpm[Mo_number + 1];         // 各轮目标转速 RPM（1 基，下标 1..4）
    MecSolve(vx_solve, vy_solve, wz, rpm);   // 运动学解算 → rpm[1..4]

    /* 目标每 10ms 更新；轮速 PID 只在 30ms 新测速到来时计算一次：
     * 避免同一个误差被积分 3 次，也让 D 项基于新采样计算（否则 D 会放大噪声）。 */
    for (int i = 1; i <= Mo_number; i++) {
        Mo_PID[i].Target = rpm[i];
    }
    if (speed_update_ready) {
        speed_update_ready = 0;
        for (int i = 1; i <= Mo_number; i++) {
            PID_Calculator(&Mo_PID[i]);
            Mo_Driver_pid_apply(i);
        }
    }
}

