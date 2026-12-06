//
// 电机驱动（双 PWM H 桥）
//

#include "Motor_Control.h"
#include "HW_Config.h"
#include "Overall_Struct.h"
#include "tim.h"
#include "PID_Calculator.h"
#include <math.h>

// 电机配置表：下标 = 电机 id - 1。const 放 flash，不占 RAM
const Motor_Cfg MOTOR[Mo_number] = {
    {MO1_PWM_A, MO1_PWM_B},   // 1 (A)
    {MO2_PWM_A, MO2_PWM_B},   // 2 (B)
    {MO3_PWM_A, MO3_PWM_B},   // 3 (C)
    {MO4_PWM_A, MO4_PWM_B},   // 4 (D)
};

/* H 桥双 PWM：cw -> A 路输出占空比、B 路 0；ccw -> 反之
 * 注意两路不能同时给高占空比，否则 H 桥上下管直通/刹车 */
static void Mo_Direction_singal(const Motor_Cfg *m, Mo_direction direction, uint8_t sduty) {
    uint32_t cmp = (uint32_t)sduty * ARR_Register / 100u;
    uint32_t a = (direction == cw) ? cmp : 0u;
    uint32_t b = (direction == cw) ? 0u  : cmp;
    __HAL_TIM_SetCompare(m->htim_a, m->ch_a, a);
    __HAL_TIM_SetCompare(m->htim_b, m->ch_b, b);
}

void Mo_Driver_singal(uint8_t id, Mo_direction direction, uint8_t sduty) {
    const Motor_Cfg *m = &MOTOR[id - 1];   // id 必须 1..4
    if (sduty > PWM_study_MAX) sduty = PWM_study_MAX;
    Mo_Direction_singal(m, direction, sduty);
}

/* 速度前馈：电机在小占空比有摩擦死区（约 15~20% 才起转），
 * 只靠 P/I 从 0 爬升会很慢。这里按目标转速直接给基础占空比，
 * P/I 只负责修残差，从而加快加速并减小变速时的超调。 */
#define MO_FF_MIN    15.0f   // 起转补偿（%）
#define MO_FF_GAIN   0.42f   // 每 RPM 对应占空比（%）

int8_t Mo_DbgDuty[Mo_number + 1] = {0};   // 调试：实际下发的带符号占空比（%）

void Mo_Driver_pid_apply(uint8_t id) {
    float out = Mo_PID[id].Out;
    float tgt = Mo_PID[id].Target;

    if (fabsf(tgt) > 0.5f) {
        float ff = MO_FF_MIN + MO_FF_GAIN * fabsf(tgt);
        out += (tgt >= 0.0f) ? ff : -ff;
    }
    // 限幅到 PID 的输出上限（默认 70%）
    if (out >  Mo_PID[id].OutMax) out =  Mo_PID[id].OutMax;
    if (out < -Mo_PID[id].OutMax) out = -Mo_PID[id].OutMax;

    // 方向由总输出符号决定：Out>0 -> ccw；Out<0 -> cw
    Mo_direction Dic_Out = (out >= 0) ? ccw : cw;
    float mag = fabsf(out);
    if (mag < 1.0f) mag = 0.0f;   // 1% 死区，避免目标附近高频抖振

    Mo_DbgDuty[id] = (int8_t)((out >= 0.0f) ? mag : -mag);
    Mo_Driver_singal(id, Dic_Out, (uint8_t)mag);
}

void Mo_Driver_singal_pid(uint8_t id, float Speed) {   // Speed 是带符号目标转速(RPM)

    Mo_PID[id].Target = Speed;   // 目标转速送进 PID（和 Actual 同单位 RPM）
    PID_Calculator(&Mo_PID[id]); // 算出占空比 Mo_PID[i].Out（±100）
    Mo_Driver_pid_apply(id);
}
