//
// 外设启动
//

#ifndef BLUETOOTH_MACCAR1_0_HW_INIT_H
#define BLUETOOTH_MACCAR1_0_HW_INIT_H
#include "stm32f4xx.h"
#include "tim.h"
#include "HW_Config.h"
#include "i2c.h"

void Motor_Init(void);
void Encoder_Init(void);
void IMU_Init(void);
void HW_Init(void);

/* 读取电源电压(V)：ADC1_IN8(PB0) 经分压电阻，轮询方式 */
float HW_Read_BatteryVoltage(void);

#endif //BLUETOOTH_MACCAR1_0_HW_INIT_H
