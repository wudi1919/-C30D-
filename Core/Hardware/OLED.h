//
// OLED 驱动（SSD1306，4 线软件 SPI）
// 引脚：DC=PD11  RST=PD12  SDA=PD13  SCL=PD14（CubeMX 中已配为推挽输出）
//

#ifndef __OLED_H
#define __OLED_H

#include "main.h"
#include <stdint.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;

#define OLED_Width   128
#define OLED_Height  64

#define OLED_RS_Clr()   HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, GPIO_PIN_RESET)  // DC
#define OLED_RS_Set()   HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, GPIO_PIN_SET)

#define OLED_RST_Clr()  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET)  // RST
#define OLED_RST_Set()  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET)

#define OLED_SDIN_Clr() HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET)  // SDA
#define OLED_SDIN_Set() HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET)

#define OLED_SCLK_Clr() HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET)  // SCL
#define OLED_SCLK_Set() HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET)

#define OLED_CMD  0
#define OLED_DATA 1

extern u8 OLED_GRAM[128][8];

void OLED_WR_Byte(u8 dat, u8 cmd);
void OLED_Display_On(void);
void OLED_Display_Off(void);
void OLED_Refresh_Gram(void);
void OLED_Refresh_Line(void);
void OLED_Init(void);
void OLED_Clear(void);
void OLED_DrawPoint(u8 x, u8 y, u8 t);
void OLED_ShowChar(u8 x, u8 y, u8 chr, u8 size, u8 mode);
void OLED_ShowNumber(u8 x, u8 y, u32 num, u8 len, u8 size);
void OLED_ShowString(u8 x, u8 y, const u8 *p);
void OLED_ShowString16(u8 x, u8 y, const u8 *p);
void OLED_ShowFont16(u8 x, u8 y, u8 *s);
void OLED_ShowCHinese(u8 x, u8 y, u8 *str);
void OLED_ShowFont12(u8 x, u8 y, u8 *s);
void OLED_ShowCHinese12(u8 x, u8 y, u8 *str);
void OLED_Show_POT(void);
void OLED_DrawPoint_Shu(u8 x, u8 y, u8 t);
void OLED_Set_Pos(unsigned char x, unsigned char y);
void oled_showfloat(const float needtoshow, u8 show_x, u8 show_y, u8 zs_num, u8 xs_num);
void OLED_DrawBMP(unsigned char x0, unsigned char y0, unsigned char x1, unsigned char y1, const unsigned char BMP[]);

#endif
