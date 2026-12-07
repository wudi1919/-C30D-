//
// 应用层入口：上电初始化与主循环任务调度
//

#ifndef MAC_WHEELTEC_APP_H
#define MAC_WHEELTEC_APP_H

#include <stdint.h>

/* 上电初始化：外设自检、OLED 启动画面、四轮自检、PID 默认参数 */
void App_Init(void);

/* 主循环单次调度：内部按 SysTick 分频出 10ms 控制节拍 */
void App_Loop(void);

/* 模式提示：按键/串口切换航向闭环或小陀螺后，在 OLED 上显示 1.5s 提示 */
void App_ShowModeToast(uint8_t kind);   // 0=YAW 闭环提示，1=小陀螺提示

#endif //MAC_WHEELTEC_APP_H
