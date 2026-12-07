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

/* 速度前馈：实测维持转速所需占空比 ≈ 50% + 0.06%/RPM
 * （低速段静摩擦/辊子侧滑占主导，0~100 RPM 都要约 60% 占空比才能稳住）。
 * 前馈负责主要占空比，P/I 只修残差：起步不再依赖积分慢慢爬，
 * 因此没有积分超调，也不会在目标变化时来回抖。
 * KNEE 让前馈在 0~40 RPM 内平滑建立，避免目标过零时出现占空比阶跃。 */
#define MO_FF_BASE   55.0f   // 低速基础占空比(%)
#define MO_FF_GAIN   0.06f   // 每 RPM 增量(%/RPM)
#define MO_FF_KNEE    5.0f   // 前馈建立转速(RPM)：只在 0~5 RPM 内渐入，避免低速目标被砍掉

int8_t Mo_DbgDuty[Mo_number + 1] = {0};   // 调试：实际下发的带符号占空比（%）

void Mo_Driver_pid_apply(uint8_t id) {
    float out = Mo_PID[id].Out;
    float tgt = Mo_PID[id].Target;

    /* 平滑前馈：按 |目标| 在 0~40 RPM 内线性建立，目标过零时连续过零 */
    float ff = (MO_FF_BASE + MO_FF_GAIN * fabsf(tgt)) *
               fminf(fabsf(tgt) / MO_FF_KNEE, 1.0f);
    out += (tgt >= 0.0f) ? ff : -ff;

    // 限幅到 PID 的输出上限（默认 70%）
    if (out >  Mo_PID[id].OutMax) out =  Mo_PID[id].OutMax;
    if (out < -Mo_PID[id].OutMax) out = -Mo_PID[id].OutMax;

    // 方向由总输出符号决定：Out>0 -> ccw；Out<0 -> cw
    Mo_direction Dic_Out = (out >= 0) ? ccw : cw;
    float mag = fabsf(out);

    Mo_DbgDuty[id] = (int8_t)((out >= 0.0f) ? mag : -mag);
    Mo_Driver_singal(id, Dic_Out, (uint8_t)mag);
}

/* 低速增益调度：测速在低速时只有 7.7 RPM/计数的分辨率，P 项会把量化噪声
 * 放大成起停过冲和抖动。80 RPM 以下把 Kp 线性降到 25%，高速段保持设定值。
 * 注意：kp_base 在上电后第一次调用时锁存，之后在线改 Kp（BB66）不会改变基准。 */
#define MO_LOWSPD_RPM   80.0f
#define MO_LOWSPD_KMIN  0.25f
static float kp_base[Mo_number + 1] = {0};

void Mo_Driver_singal_pid(uint8_t id, float Speed) {   // Speed 是带符号目标转速(RPM)

    if (kp_base[id] == 0.0f) {
        kp_base[id] = Mo_PID[id].Kp;
    }
    float at = fabsf(Speed);
    float scale = (at < MO_LOWSPD_RPM)
                ? (MO_LOWSPD_KMIN + (1.0f - MO_LOWSPD_KMIN) * at / MO_LOWSPD_RPM)
                : 1.0f;
    Mo_PID[id].Kp = kp_base[id] * scale;

    Mo_PID[id].Target = Speed;   // 目标转速送进 PID（和 Actual 同单位 RPM）
    PID_Calculator(&Mo_PID[id]); // 算出占空比 Mo_PID[i].Out（±100）
    Mo_Driver_pid_apply(id);
}
