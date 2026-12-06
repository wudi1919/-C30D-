//
// 电机驱动（双 PWM H 桥）
//

#ifndef BLUETOOTH_MACCAR1_0_MOTOR_CONTROL_H
#define BLUETOOTH_MACCAR1_0_MOTOR_CONTROL_H
#include "Overall_Struct.h"
#include "HW_Config.h"

typedef enum {
    cw,
    ccw
} Mo_direction;

typedef struct {
    TIM_HandleTypeDef *htim_a;
    uint32_t ch_a;
    TIM_HandleTypeDef *htim_b;
    uint32_t ch_b;
} Motor_Cfg;

extern const Motor_Cfg MOTOR[];   // 下标 = 电机 id - 1

void Mo_Driver_singal(uint8_t id, Mo_direction direction, uint8_t sduty);
void Mo_Driver_singal_pid(uint8_t id, float Speed);
void Mo_Driver_pid_apply(uint8_t id);   // 用当前 PID 输出刷新 PWM（不重算 PID）

extern int8_t Mo_DbgDuty[];             // 调试：实际下发占空比（%，带符号）

#endif //BLUETOOTH_MACCAR1_0_MOTOR_CONTROL_H
