//
// 编码器读取
//

#include "Encoder.h"
#include "HW_Config.h"
#include "tim.h"

static const TIM_HandleTypeDef* ENC_TIM[Mo_number] = {
    Encoder_TIM_1,   // &htim2
    Encoder_TIM_2,   // &htim3
    Encoder_TIM_3,   // &htim4
    Encoder_TIM_4,   // &htim5
};

uint16_t Encoder_Read(uint8_t id) {
    return __HAL_TIM_GET_COUNTER(ENC_TIM[id - 1]);   // id 必须 1..4
}
