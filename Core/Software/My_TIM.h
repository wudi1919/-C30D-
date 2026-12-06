//
// Created by Ken on 2026/10/28.
//

#ifndef BLUETOOTH_MACCAR_MY_TIM_H
#define BLUETOOTH_MACCAR_MY_TIM_H

#include <stdint.h>

void Tim_Init(void);

/* Consume accumulated TIM6 periods. */
uint32_t Tim_TakePendingTicks(void);

#endif //BLUETOOTH_MACCAR_MY_TIM_H
