//
// Created by Ken on 2026/10/28.
//

#include "My_TIM.h"
#include "tim.h"

static volatile uint32_t tim6_pending_ticks = 0;

uint32_t Tim_TakePendingTicks(void) {
    uint32_t ticks;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ticks = tim6_pending_ticks;
    tim6_pending_ticks = 0;
    if (primask == 0U) __enable_irq();
    return ticks;
}

void Tim_Init(void) {
    HAL_TIM_Base_Start_IT(&htim6);
}

/* 中断里只置标志，具体控制逻辑放主循环：
 * PID、读编码器、MPU6050 的 I2C 读写都不该在中断里做，会卡死系统 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        if (tim6_pending_ticks < UINT32_MAX) tim6_pending_ticks++;
    }
}
