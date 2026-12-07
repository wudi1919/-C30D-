//
// Created by Ken on 2026/11/5.
//

#ifndef BLUETOOTH_MACCAR1_0_CHASSIS_CONTROL_H
#define BLUETOOTH_MACCAR1_0_CHASSIS_CONTROL_H
#include "stm32f4xx.h"
#include"EulerAnglesSolve.h"
#include"Overall_Struct.h"
void Chassis_Speed_Feedback(uint32_t elapsed_ticks);

typedef struct {
    int16_t Vx;
    int16_t Vy;
    int16_t omega;
}Chassis_State;

void Chassis_Driver(Chassis_State*Chassis);

/* 小陀螺自转速度（单位：车轮等效 RPM）：
 * 指令为 0 时用默认 120 RPM（≈3.0 rad/s ≈ 172°/s），可调范围 16~200 RPM
 * （200 RPM ≈ 5 rad/s ≈ 290°/s 运动学，实际受麦轮打滑约 65~75%） */
#define CHASSIS_SPIN_RPM_DEFAULT 120.0f
#define CHASSIS_SPIN_RPM_MIN     16.0f
#define CHASSIS_SPIN_RPM_MAX     200.0f

/* 航向环：目标航向 = 指令角速度积分，PID 输出直接作为底盘 omega */
float Chassis_Omega_Loop(float omega_cmd_rad_s, uint8_t chassis_active);
void  Chassis_Omega_SetGains(float kp, float ki, float kd);
float Chassis_GetYawGyro(void);   // 陀螺积分航向(°)，调试用
float Chassis_GetOmegaOut(void);  // 航向环最终输出 ω(rad/s)，调试用
void  Chassis_GetYawDebug(float *target_deg, float *pid_out, float *rate_damp);  // 航向环内部量，调试用

/* 两个独立开关：上电默认均为 0（开环、小陀螺关闭） */
void    Chassis_SetYawLoop(uint8_t en);   // 1=航向闭环，0=开环
uint8_t Chassis_GetYawLoop(void);
void    Chassis_SetSpin(uint8_t en);      // 1=开启世界系小陀螺（优先于航向环）
uint8_t Chassis_GetSpin(void);

extern Chassis_State Chassis_ST;
#endif //BLUETOOTH_MACCAR1_0_CHASSIS_CONTROL_H
