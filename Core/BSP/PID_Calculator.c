//
// Created by Ken on 2026/10/18.
//

#include "PID_Calculator.h"
#include "stm32f4xx.h"
#include "Overall_Struct.h"
#include <math.h>

PID_Data Mo_PID[Mo_number + 1] = {0};

/**
 * @brief  位置式 PID 计算（速度环单环）
 * @param  p 指向 PIO_Data 的指针（不能为 NULL）
 * @note   内部完成抗饱和积分 + 积分/输出双限幅，结果写回 p->Out
 */

void PID_Calculator(PID_Data * p) {
    if (p == NULL) return;   // 空指针防护，防止死机

    /* 获取本次误差和上次误差 */
    p->Error1 = p->Error0;                       // 上次误差
    p->Error0 = p->Target - p->Actual;           // 本次误差 = 目标 - 实际

    /* 抗饱和积分：输出顶在上限且误差仍为正时停止积分；顶在下限且误差仍为负时停止积分。
     * 积分分离：误差很大（起步/换向）时不积分，避免积分在加速段累积成超调。 */
    int sat_hi = (p->Out >=  p->OutMax) && (p->Error0 > 0);
    int sat_lo = (p->Out <= -p->OutMax) && (p->Error0 < 0);
    int gate_ok = (p->IntGate <= 0.0f) || (fabsf(p->Error0) < p->IntGate);
    if (!sat_hi && !sat_lo && gate_ok) {
        p->ErrorInt += p->Error0;
    }

    /* 双保险：对误差积分做一道硬限幅 */
    if (p->ErrorInt >  p->IntMax) p->ErrorInt =  p->IntMax;
    if (p->ErrorInt < -p->IntMax) p->ErrorInt = -p->IntMax;

    /* 微分项：对测量值微分（避免目标阶跃的微分冲击），并做一阶低通抑制量化噪声 */
    float d_raw = -p->Kd * (p->Actual - p->ActualPrev);
    p->D_Filt += 0.5f * (d_raw - p->D_Filt);
    p->ActualPrev = p->Actual;

    /* 位置式 PID 计算 */
    p->Out = p->Kp * p->Error0 + p->Ki * p->ErrorInt + p->D_Filt;

    /* 输出限幅（±OutMax） */
    if (p->Out >  p->OutMax) p->Out =  p->OutMax;
    if (p->Out < -p->OutMax) p->Out = -p->OutMax;
}

/**
 * @brief  配置 PID 参数（Kp/Ki/Kd 及输出、积分限幅）
 * @param  p 指向 PIO_Data 的指针（不能为 NULL）
 */

void PID_config(PID_Data * p, float kp, float ki, float kd, float OutMax, float IntMax) {
    if (p == NULL) return;   // 空指针防护，防止死机
    p->Kp     = kp;
    p->Ki     = ki;
    p->Kd     = kd;
    p->OutMax = OutMax;
    p->IntMax = IntMax;
}
