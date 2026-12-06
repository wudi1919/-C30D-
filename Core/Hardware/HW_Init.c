//
// 外设启动：PWM / 编码器 / ICM20948
//

#include "HW_Init.h"
#include "HW_Config.h"
#include "ICM20948.h"
#include "adc.h"
#include "stm32f4xx.h"

void Motor_Init(void) {
    // 每路电机两个 PWM 通道，必须逐个启动
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);   // 电机3 C
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);   // 电机4 D
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);   // 电机2 B
    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);  // 电机1 A
    HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);
}

void Encoder_Init(void) {
    HAL_TIM_Encoder_Start(Encoder_TIM_1, TIM_CHANNEL_ALL);   // TIM2
    HAL_TIM_Encoder_Start(Encoder_TIM_2, TIM_CHANNEL_ALL);   // TIM3
    HAL_TIM_Encoder_Start(Encoder_TIM_3, TIM_CHANNEL_ALL);   // TIM4
    HAL_TIM_Encoder_Start(Encoder_TIM_4, TIM_CHANNEL_ALL);   // TIM5
}

void IMU_Init(void) {
    ICM20948_Init(&hi2c2);   // 板载 ICM20948，I2C2(PB10/PB11)
}

void HW_Init(void) {
    Motor_Init();
    Encoder_Init();
    IMU_Init();
}

/* ---- 电源电压检测 ---------------------------------------------------------
 * ADC1_IN8(PB0) -> 分压电阻 -> 电池正极
 * BATTERY_DIV_RATIO：分压比，按实车用万用表标定（默认 11:1，WHEELTEC 常见值）
 * --------------------------------------------------------------------------*/
#define BATTERY_DIV_RATIO 11.0f    // (R上 + R下) / R下
#define BATTERY_ADC_VREF  3.3f
#define BATTERY_ADC_FULL  4095.0f
#define BATTERY_LPF_ALPHA 0.2f

float HW_Read_BatteryVoltage(void) {
    static float   v_filt = 0.0f;
    static uint8_t inited = 0;

    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return v_filt;
    }
    if (HAL_ADC_PollForConversion(&hadc1, 5) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return v_filt;
    }
    uint32_t raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    float v = (float)raw / BATTERY_ADC_FULL * BATTERY_ADC_VREF * BATTERY_DIV_RATIO;
    if (!inited) {
        v_filt = v;
        inited = 1;
    } else {
        v_filt += BATTERY_LPF_ALPHA * (v - v_filt);
    }
    return v_filt;
}
