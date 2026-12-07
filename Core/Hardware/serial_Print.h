//
// 串口层（蓝牙 USART2：PD5=TX / PD6=RX）
//

#ifndef PWM_CHASSIS_CONTROL_SERIAL_PRINT_H
#define PWM_CHASSIS_CONTROL_SERIAL_PRINT_H

#include <stdint.h>
#include "PID_Calculator.h"

#define RX_BUFFER_SIZE 256
#define RX1_BUFFER_SIZE 64

/* 串口选择：蓝牙接 USART2（PD5/PD6）
 * USART1（PA9/PA10）留给 Type-C 调试口 */
#define SERIAL_UART      huart2
#define SERIAL_UART_INST USART2

extern uint8_t  rx_buffer[RX_BUFFER_SIZE];
extern volatile uint16_t rx_length;
extern volatile uint8_t  rx_flag;
extern uint8_t  rx1_buffer[RX1_BUFFER_SIZE];
extern volatile uint16_t rx1_length;
extern volatile uint8_t  rx1_flag;
extern volatile uint8_t  g_imu_dbg;

void Serial_Init(void);
void UART_Print_singal(uint8_t Byte);
void Print_Array(uint8_t *Array, uint8_t length);
void Serial_SendString(const char *String);
void Serial_Printf(const char *format, ...);
void UART_Data_Read(void);
void PID_PFINT(PID_Data * p);
void PID_PFINT_ALL(void);
void PID_YAW_DBG(void);
void PID_PFINT_ALL_DBG(void);
void PID_IMU_DBG(void);
void PID_MAG_RANGE_DBG(void);
#endif //PWM_CHASSIS_CONTROL_SERIAL_PRINT_H
