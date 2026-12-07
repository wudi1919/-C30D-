//
// 应用层入口：上电初始化与主循环任务调度
//
// main.c 只负责 HAL 初始化，具体任务都在这里按节拍调度：
//   10ms  控制节拍：按键、测速、运动解算、轮速环
//   20ms  IMU 读取与姿态解算
//   30ms  遥测输出（VOFA+ FireWater）
//  100ms  OLED 刷新
//

#include "App.h"
#include "main.h"
#include "i2c.h"
#include "iwdg.h"
#include "HW_Init.h"
#include "Chassis_Control.h"
#include "PID_Calculator.h"
#include "serial_Print.h"
#include "ICM20948.h"
#include "OLED.h"
#include "EulerAnglesSolve.h"
#include "Motor_Control.h"
#include <stdio.h>

/* 控制节拍（SysTick 计数，单位 ms） */
#define APP_CTRL_PERIOD_MS   10U
#define APP_IMU_PERIOD_MS    20U
#define APP_TELEM_PERIOD_MS  30U
#define APP_OLED_PERIOD_MS  100U

/* 按键时序（10ms 计数） */
#define APP_KEY_LONG_CNT     60U    // 长按 0.6s
#define APP_KEY_CLICK_MS    400U    // 双击判定窗口
#define APP_KEY_DEBOUNCE      2U    // 短按消抖 20ms

/* 上电自检 */
#define APP_SELFTEST_DUTY    15U    // 自检占空比(%)
#define APP_SELFTEST_RUN_MS 300U    // 每轮转动时长
#define APP_SELFTEST_GAP_MS 150U    // 轮间停顿

/* ---------------- 模块内部状态 ---------------- */
static ICM20948_Data_t imu_data;      // 六轴原始数据
static uint8_t  imu_fail_cnt = 0;     // IMU 连续读失败计数（用于自动重新初始化）
static uint16_t imu_div = 0;          // IMU 分频计数
static uint32_t ctrl_acc = 0;         // 控制周期累积（ms）

static uint16_t oled_div = 0;         // OLED 分频计数
static uint8_t  oled_page = 0;        // 页面：0=速度页 1=欧拉角页（PE0 短按切换）
static uint8_t  oled_msg = 0;         // 1=正在显示临时提示
static uint8_t  oled_msg_kind = 0;    // 0=YAW 闭环提示 1=小陀螺提示
static uint32_t oled_msg_until = 0;   // 临时提示结束时刻

static uint16_t key_hold = 0;         // PE0 按下持续时间（10ms 计数）
static uint8_t  key_long_done = 0;    // 本次长按已触发（避免重复）
static uint8_t  click_cnt = 0;        // PE0 短按计数（双击检测）
static uint32_t click_tick = 0;       // 首次短按松手时刻

static uint32_t beep_off_tick = 0;    // 蜂鸣器关闭时刻，0=未在响

/* ---------------- 内部函数声明 ---------------- */
static void App_BootDelay(uint32_t ms);
static void App_Beep(uint32_t now_ms, uint32_t dur_ms);
static void App_BeepPoll(void);
static void App_MotorSelfTest(void);
static void App_PidDefaults(void);
static void App_KeyProcess(uint32_t now_ms);
static void App_ImuRead(void);
static void App_DisplayRefresh(void);
static void App_ControlTick(uint32_t now_ms);
static void OLED_FmtTenths(char *buf, size_t n, const char *tag, float v);

/* ---------------- 对外接口 ---------------- */

void App_ShowModeToast(uint8_t kind)
{
  oled_msg       = 1U;
  oled_msg_kind  = kind ? 1U : 0U;
  oled_msg_until = HAL_GetTick() + 1500U;
  OLED_Clear();
}

void App_Init(void)
{
  HAL_IWDG_Refresh(&hiwdg);   // 立即喂一次，争取启动时间
  HW_Init();                  // 电机 PWM、编码器、ICM20948 初始化
  HAL_IWDG_Refresh(&hiwdg);

  Serial_Init();              // 蓝牙 USART2 DMA 空闲中断接收

  OLED_Init();
  HAL_IWDG_Refresh(&hiwdg);
  OLED_ShowString16(0, 0, (const u8 *)"Kenkawa");
  OLED_Refresh_Gram();

  // 上电蜂鸣一声（启动阶段阻塞延时，不依赖主循环定时）
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  App_BootDelay(100);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  App_MotorSelfTest();
  App_PidDefaults();
}

void App_Loop(void)
{
  static uint32_t last_ctrl_tick = 0;

  HAL_IWDG_Refresh(&hiwdg);   // 喂狗（约 2s 超时）
  UART_Data_Read();           // 解析串口帧 -> 目标速度 / 在线调 PID

  /* 用 SysTick(HAL_GetTick) 做 1ms 基准，不依赖 TIM6 中断 */
  uint32_t now_tick = HAL_GetTick();
  uint32_t elapsed_ticks = now_tick - last_ctrl_tick;
  if (elapsed_ticks == 0U) {
    return;
  }
  last_ctrl_tick = now_tick;
  ctrl_acc += elapsed_ticks;
  if (ctrl_acc >= APP_CTRL_PERIOD_MS) {
    App_ControlTick(now_tick);
  }
}

/* ---------------- 启动阶段 ---------------- */

/* 启动阶段延时：分段喂狗。IWDG 在 MX_IWDG_Init() 后立即开始计时，
 * 而开机初始化 + 四轮自检总耗时 > 2s，若期间不喂狗会形成复位循环 */
static void App_BootDelay(uint32_t ms)
{
  while (ms > 0U) {
    uint32_t step = (ms > 100U) ? 100U : ms;
    HAL_Delay(step);
    HAL_IWDG_Refresh(&hiwdg);
    ms -= step;
  }
}

/* 上电自检：四轮依次低速转动，确认驱动链路（车必须架空） */
static void App_MotorSelfTest(void)
{
  for (uint8_t i = 1; i <= 4; i++) {
    Mo_Driver_singal(i, ccw, APP_SELFTEST_DUTY);
    App_BootDelay(APP_SELFTEST_RUN_MS);
    Mo_Driver_singal(i, ccw, 0);
    App_BootDelay(APP_SELFTEST_GAP_MS);
  }
}

/* 速度环默认参数（轮速环与 30ms 测速同节拍；含速度前馈，P/I 只修残差）
 * OutMax 与硬件占空比上限 PWM_study_MAX 一致，抗积分饱和才有效 */
static void App_PidDefaults(void)
{
  for (int i = 1; i <= Mo_number; i++) {
    PID_config(&Mo_PID[i], 0.30f, 0.02f, 0.50f, 100.0f, 2000.0f);
    Mo_PID[i].IntGate = 12.0f;   // 误差 >12 RPM（起步/换向）时暂停积分，抑制超调
  }
}

/* ---------------- 周期任务 ---------------- */

/* 10ms 控制节拍 */
static void App_ControlTick(uint32_t now_ms)
{
  static uint32_t spd_acc = 0;    // 测速窗口累积
  static uint16_t pfint_div = 0;  // 遥测分频

  spd_acc += ctrl_acc;
  ctrl_acc = 0U;

  App_KeyProcess(now_ms);
  App_BeepPoll();

  if (spd_acc >= APP_TELEM_PERIOD_MS) {   // 30ms 测速窗口，降低低速量化噪声
    Chassis_Speed_Feedback(spd_acc);
    spd_acc = 0U;
  }

  Chassis_Driver(&Chassis_ST);            // 运动学解算 + 各轮 PID

  if (++pfint_div >= 3) {                 // 每 30ms 输出一帧遥测
    pfint_div = 0;
    PID_YAW_DBG();                        // 航向环 + 四轮对比输出
  }

  if (++imu_div >= 2) {                   // 每 20ms 读一次 IMU
    imu_div = 0;
    App_ImuRead();
  }

  if (++oled_div >= 10) {                 // 每 100ms 刷新 OLED
    oled_div = 0;
    App_DisplayRefresh();
  }
}

/* PE0 按键：短按切页；连续按两次切换小陀螺；长按 0.6s 切换航向闭环 */
static void App_KeyProcess(uint32_t now_ms)
{
  uint8_t key_pressed = (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET);

  if (key_pressed) {
    if (key_hold < 1000U) key_hold++;
    if (!key_long_done && key_hold >= APP_KEY_LONG_CNT) {
      key_long_done = 1;
      click_cnt = 0U;                         // 长按不参与双击判定
      Chassis_SetYawLoop(!Chassis_GetYawLoop());
      App_ShowModeToast(0);
      App_Beep(now_ms, 100U);
    }
  } else {
    if (key_hold >= APP_KEY_DEBOUNCE && !key_long_done) {   // 短按松手
      if (click_cnt == 0U) {
        click_cnt  = 1U;                      // 第一次：等 400ms 看有没有第二击
        click_tick = now_ms;
      } else if ((now_ms - click_tick) <= APP_KEY_CLICK_MS) {
        click_cnt = 0U;                       // 连续两次：切换小陀螺
        Chassis_SetSpin(!Chassis_GetSpin());
        App_ShowModeToast(1);
        App_Beep(now_ms, 100U);
      } else {
        click_cnt  = 1U;
        click_tick = now_ms;
      }
    }
    key_hold = 0;
    key_long_done = 0;
  }

  // 单击超时（400ms 内没有第二击）：切页
  if (!key_pressed && click_cnt == 1U && (now_ms - click_tick) > APP_KEY_CLICK_MS) {
    click_cnt = 0U;
    oled_page ^= 1;
    OLED_Clear();
  }
}

/* 蜂鸣器：非阻塞定时关闭 */
static void App_Beep(uint32_t now_ms, uint32_t dur_ms)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  beep_off_tick = now_ms + dur_ms;
}

static void App_BeepPoll(void)
{
  if (beep_off_tick != 0U && (int32_t)(HAL_GetTick() - beep_off_tick) >= 0) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    beep_off_tick = 0U;
  }
}

/* IMU 读取与姿态解算；连续失败且停车时重新初始化（避免运动中的陀螺零偏标定） */
static void App_ImuRead(void)
{
  if (ICM20948_ReadData(&hi2c2, &imu_data) == HAL_OK) {
    imu_fail_cnt = 0;
    EulerSolve(&imu_data, &Euler);          // 9 轴 AHRS -> roll/pitch/yaw
  } else if (++imu_fail_cnt >= 3 &&
             Chassis_ST.Vx == 0 && Chassis_ST.Vy == 0 && Chassis_ST.omega == 0) {
    imu_fail_cnt = 0;
    ICM20948_Init(&hi2c2);
  }
}

/* OLED 两页显示（16px 字模，行距 16） */
static void App_DisplayRefresh(void)
{
  char buf[24];

  // 长按切换模式后的临时提示，结束后恢复之前的页面
  if (oled_msg && (int32_t)(HAL_GetTick() - oled_msg_until) >= 0) {
    oled_msg = 0;
    OLED_Clear();
  }

  if (oled_msg) {
    if (oled_msg_kind == 0U) {
      OLED_ShowString16(0, 0, (const u8 *)"YAW LOOP:");
      OLED_ShowString16(0, 16, (const u8 *)(Chassis_GetYawLoop() ? "CLOSED" : "OPEN"));
    } else {
      OLED_ShowString16(0, 0, (const u8 *)"SPIN:");
      OLED_ShowString16(0, 16, (const u8 *)(Chassis_GetSpin() ? "ON" : "OFF"));
    }
  } else if (oled_page == 0) {
    // 速度页
    int mv = (int)(HW_Read_BatteryVoltage() * 1000.0f + 0.5f);
    snprintf(buf, sizeof(buf), "PWR:%d.%01dV", mv / 1000, (mv % 1000) / 100);
    OLED_ShowString16(0, 0, (const u8 *)buf);
    snprintf(buf, sizeof(buf), "Vx:%5d", (int)Chassis_ST.Vx);
    OLED_ShowString16(0, 16, (const u8 *)buf);
    snprintf(buf, sizeof(buf), "Vy:%5d", (int)Chassis_ST.Vy);
    OLED_ShowString16(0, 32, (const u8 *)buf);
    snprintf(buf, sizeof(buf), "W:%5d %c", (int)Chassis_ST.omega,
             Chassis_GetYawLoop() ? 'C' : 'O');   // C=航向闭环, O=开环
    OLED_ShowString16(0, 48, (const u8 *)buf);
  } else {
    // 欧拉角页：横滚 / 俯仰 / 航向
    OLED_FmtTenths(buf, sizeof(buf), "R:", Euler.roll);
    OLED_ShowString16(0, 0, (const u8 *)buf);
    OLED_FmtTenths(buf, sizeof(buf), "P:", Euler.pitch);
    OLED_ShowString16(0, 16, (const u8 *)buf);
    OLED_FmtTenths(buf, sizeof(buf), "Y:", Euler.yaw);
    OLED_ShowString16(0, 32, (const u8 *)buf);
    OLED_ShowString16(0, 48, (const u8 *)(Chassis_GetYawLoop() ? "YAW:CLOSED" : "YAW:OPEN  "));
  }

  OLED_Refresh_Gram();
}

/* 格式化一位小数的角度，例如 "R:-12.3"
 * 注意：工程用 newlib-nano 且未开启 _printf_float，不能用 "%f" */
static void OLED_FmtTenths(char *buf, size_t n, const char *tag, float v)
{
  int t = (int)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));
  int neg = (t < 0);
  int a = neg ? -t : t;
  snprintf(buf, n, "%s%s%d.%d", tag, neg ? "-" : "", a / 10, a % 10);
}
