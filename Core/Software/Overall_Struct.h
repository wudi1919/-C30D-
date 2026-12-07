//
// Created by Ken on 2026/11/4.
//

#ifndef BLUETOOTH_MACCAR1_0_OVERALL_STRUCT_H
#define BLUETOOTH_MACCAR1_0_OVERALL_STRUCT_H
#include "stm32f4xx.h"

typedef struct {
    float Actual;     // 实际转速 RPM（带符号，可正可负）
    float Target;     // 目标转速 RPM（带符号，可正可负）
    float Error0;     // 本次误差 = Target - Actual（带符号）
    float Error1;     // 上次误差（带符号）
    float ErrorInt;   // 误差积分（带符号）
    float OutMax;     // 输出限幅（±）
    float IntMax;     // 误差积分限幅（±）
    float Kp;
    float Ki;
    float Kd;
    float Out;        // PID 输出（±OutMax，即 ±100 占空比 %）
    float ActualPrev; // 上次实际值（D 项对测量值微分，避免目标阶跃时微分冲击）
    float D_Filt;     // 滤波后的微分项
    float IntGate;    // 积分分离阈值(RPM)：|误差|≥它时暂停积分，0=不启用
} PID_Data;

#endif //BLUETOOTH_MACCAR1_0_OVERALL_STRUCT_H
