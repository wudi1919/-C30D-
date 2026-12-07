//
// 硬件配置（C30D 主板 / R550 四驱 / MG310P20）
//

#ifndef PWM_CHASSIS_CONTROL_HW_CONFIG_H
#define PWM_CHASSIS_CONTROL_HW_CONFIG_H
#include "main.h"
#include "tim.h"

/* 电机 1~4 = A/B/C/D，每路 H 桥由两路 PWM 控制（无方向 GPIO）
 * 电机1(A): PB8=TIM10_CH1, PB9=TIM11_CH1
 * 电机2(B): PE5=TIM9_CH1,  PE6=TIM9_CH2
 * 电机3(C): PE9=TIM1_CH1,  PE11=TIM1_CH2
 * 电机4(D): PE13=TIM1_CH3, PE14=TIM1_CH4
 */
#define MO1_PWM_A &htim10, TIM_CHANNEL_1
#define MO1_PWM_B &htim11, TIM_CHANNEL_1

#define MO2_PWM_A &htim9,  TIM_CHANNEL_2
#define MO2_PWM_B &htim9,  TIM_CHANNEL_1

/* 电机 C/D 的 PWM1/PWM2 与 A/B 相反（与官方 motor.h 一致）
 * 电机3(C): PE11=TIM1_CH2 为 PWM1, PE9=TIM1_CH1 为 PWM2
 * 电机4(D): PE14=TIM1_CH4 为 PWM1, PE13=TIM1_CH3 为 PWM2 */
#define MO3_PWM_A &htim1,  TIM_CHANNEL_2
#define MO3_PWM_B &htim1,  TIM_CHANNEL_1

#define MO4_PWM_A &htim1,  TIM_CHANNEL_3
#define MO4_PWM_B &htim1,  TIM_CHANNEL_4

#define PWM_study_MAX 100u  // 占空比上限(%)：为追求最高车速放开到 100%（驱动注意散热）
#define Mo_number 4
#define ARR_Register 200u   // PSC=167, ARR=199 -> 5kHz

#define CMD_SCALE 1000.0f   // AA帧命令缩放：实际值(m/s 或 rad/s) = 原始int16值 / 1000

/* 编码器：A->TIM2, B->TIM3, C->TIM4, D->TIM5（均为 TI12，ARR=1039 -> 1040计数/圈） */
#define Encoder_TIM_1  &htim2
#define Encoder_TIM_2  &htim3
#define Encoder_TIM_3  &htim4
#define Encoder_TIM_4  &htim5

/* 底盘几何参数（按整车实测修正） */
#define L_chassis 0.09f
#define W_chassis 0.16f
#define K_chassis ((L_chassis+W_chassis)/2)

#define R_wheel 0.03f
#endif //PWM_CHASSIS_CONTROL_HW_CONFIG_H
/*
 * 串口帧说明
 * 帧头 BB：设置 PID 参数，rx_buffer[8]/[9]/[10]：0 为负，1 为正
 * 帧头 AA：设置 Vx, Vy, omega
 */
