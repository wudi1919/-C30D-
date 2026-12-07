//
// Created by Ken on 2026/10/19.
//

#include "serial_Print.h"
#include "usart.h"
#include "stm32f4xx.h"
#include <stdio.h>
#include <stdarg.h>
#include "PID_Calculator.h"
#include"Chassis_Control.h"
#include "main.h"
#include "App.h"
#include "Encoder.h"
#include "Motor_Control.h"
#include "ICM20948.h"
#include "EulerAnglesSolve.h"

uint8_t rx_buffer[RX_BUFFER_SIZE] = {0};
volatile uint16_t rx_length = 0;
volatile uint8_t rx_flag = 0;
volatile uint32_t uart2_err = 0;   // USART2 错误计数（溢出/帧错/噪声）

/* 所有串口共用一套帧解析：不区分口，靠帧头判断帧类型 */
uint8_t rx1_buffer[RX1_BUFFER_SIZE] = {0};   // USART1 接收缓冲
volatile uint16_t rx1_length = 0;
volatile uint8_t  rx1_flag = 0;
volatile uint8_t  g_imu_dbg = 0;                  // 'i' 切换姿态调试输出
/* UART5（雷达口 PC12=TX / PD2=RX）：无线调试串口 */
UART_HandleTypeDef huart5;
static uint8_t rx5_buffer[64] = {0};
static volatile uint16_t rx5_length = 0;
static volatile uint8_t  rx5_flag = 0;

static UART_HandleTypeDef *g_dbg_uart = &huart5;  // 默认发到无线调试口(UART5)  // 调试行跟随最近一次收到命令的口

/* 调试行同时发到 USART1 和 USART2：哪个口接了线都能看到 */
static void Dbg_Send_Both(const char *s, uint16_t n) {
    HAL_UART_Transmit(g_dbg_uart, (uint8_t *)s, n, 20);
    if (g_dbg_uart != &huart5) {
        HAL_UART_Transmit(&huart5, (uint8_t *)s, n, 20);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        uart2_err++;
    }
    /* 高速旋转/电机干扰下容易出现 ORE/FE/NE，HAL 会中止接收。
     * 这里清错误标志并重新挂起接收，否则串口会永久收不到命令。 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    if (huart->Instance == SERIAL_UART_INST) {
        HAL_UARTEx_ReceiveToIdle_DMA(huart, rx_buffer, RX_BUFFER_SIZE);
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
    } else if (huart->Instance == USART1) {
        HAL_UARTEx_ReceiveToIdle_IT(huart, rx1_buffer, RX1_BUFFER_SIZE);
    } else if (huart->Instance == UART5) {
        HAL_UARTEx_ReceiveToIdle_IT(huart, rx5_buffer, sizeof(rx5_buffer));
    }
}

/* UART5 初始化：无线调试器接在雷达口上 */
void Serial5_Init(void) {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_UART5_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_12;              // TX
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin       = GPIO_PIN_2;               // RX
    HAL_GPIO_Init(GPIOD, &gpio);

    huart5.Instance          = UART5;
    huart5.Init.BaudRate     = 115200;
    huart5.Init.WordLength   = UART_WORDLENGTH_8B;
    huart5.Init.StopBits     = UART_STOPBITS_1;
    huart5.Init.Parity       = UART_PARITY_NONE;
    huart5.Init.Mode         = UART_MODE_TX_RX;
    huart5.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart5.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart5);

    HAL_NVIC_SetPriority(UART5_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
    HAL_UARTEx_ReceiveToIdle_IT(&huart5, rx5_buffer, sizeof(rx5_buffer));
}

void UART5_IRQHandler(void) {
    HAL_UART_IRQHandler(&huart5);
}

void Serial_Init(void) {
    Serial5_Init();   // 雷达口 UART5：无线调试串口
    HAL_UARTEx_ReceiveToIdle_DMA(&SERIAL_UART, rx_buffer, RX_BUFFER_SIZE);//这里的都是最大值
    __HAL_DMA_DISABLE_IT(SERIAL_UART.hdmarx, DMA_IT_HT);//关闭半满中断
    HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx1_buffer, RX1_BUFFER_SIZE);    // USART1 同样收帧
}

void UART_Print_singal(uint8_t Byte) {
    HAL_UART_Transmit(&SERIAL_UART, (uint8_t *)&Byte, 1, HAL_MAX_DELAY);
}


int fputc(int ch, FILE *f)
{
    UART_Print_singal(ch);//将printf的底层重定向到自己的发送字节函数
    return ch;
}

void Print_Array(uint8_t* Array, uint8_t length) {
    for (uint8_t i = 0; i < length; i++) {
        UART_Print_singal(Array[i]);
    }
}//这里数组首地址也可以是字符串首地址

// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
//     if (huart->Instance == USART4) {//写上串口判读好习惯
//         uint16_t pointer_Write_next =(pointer_Write + 1)%512;
//         if (pointer_Write_next == pointer_Read) {
//             HAL_UART_Receive_IT(&huart4, &RxData, 1);
//             return;
//         }//读取指针追上了写指针,放弃当前的数据
//         Data_buffer[pointer_Write] =   RxData;
//         pointer_Write = pointer_Write_next;
//         HAL_UART_Receive_IT(&huart4, &RxData, 1);
//     }
// }//这里是接收的函数还没有写好

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == SERIAL_UART_INST)
    {
        rx_length = Size;
        rx_flag = 1;
        HAL_UART_DMAStop(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);
        // 不在这里重开 DMA，等主循环 UART_Data_Read 解析完再重开，避免读的时候被新数据覆盖
    }
    else if (huart->Instance == USART1)
    {
        rx1_length = Size;
        rx1_flag = 1;
        __HAL_UART_CLEAR_OREFLAG(huart);
    }
    else if (huart->Instance == UART5)
    {
        rx5_length = Size;
        rx5_flag = 1;
        __HAL_UART_CLEAR_OREFLAG(huart);
    }
}

// void Serial_SendString(char *String)
void Serial_SendString(const char *String)
{
    int i;
    for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
    {
        UART_Print_singal(String[i]);		//依次调用Serial_SendByte发送每个字节数据
    }
}

// void Serial_Printf(char *format, ...)//这个是printf的重定义
void Serial_Printf(const char *format, ...)//这个是printf的重定义
{
    char String[256];				//定义字符数组
    va_list arg;					//定义可变参数列表数据类型的变量arg
    va_start(arg, format);			//从format开始，接收参数列表到arg变量
    // vsprintf(String, format, arg);	//使用vsprintf打印格式化字符串和参数列表到字符数组中
    vsnprintf(String, sizeof(String), format, arg);	//使用vsnprintf限制长度，防止栈溢出
    va_end(arg);					//结束变量arg
    Serial_SendString(String);		//串口发送字符数组（字符串）
}

// uint8_t UART_Data_Read(uint8_t *data, uint8_t max_len)
// {
//     uint8_t cnt = 0;
//     while (cnt < max_len && pointer_Read != pointer_Write)
//     {
//         data[cnt++] = Data_buffer[pointer_Read];
//         pointer_Read = (pointer_Read + 1) % 512;
//     }
//     return cnt;
// }//这里是接收的函数还没有写好这个是版本1没有写好的

/* 收帧调试：把原始字节回显到“收到命令的那个串口” */
static void Rx_Debug(const uint8_t *buf, uint16_t len, UART_HandleTypeDef *port)
{
    char dbg[80];
    int n = snprintf(dbg, sizeof(dbg), "RX(%u):", (unsigned)len);
    for (uint16_t i = 0; i < len && i < 12 && n < 70; i++) {
        n += snprintf(dbg + n, sizeof(dbg) - n, "%02X ", buf[i]);
    }
    HAL_UART_Transmit(port, (uint8_t *)dbg, (uint16_t)n, 20);
}

/* 统一帧解析：AA55=速度帧，BB66=PID 帧，单字节=调试快捷键
 * 所有串口都走这里，靠帧头判断是什么帧，不区分串口功能 */
static void Frame_Parse(const uint8_t *buf, uint16_t len, UART_HandleTypeDef *port)
{
    if (len >= 8 && buf[0] == 0xAA && buf[1] == 0x55) {
        // 多字节整数一律大端（与 BlueTooth_MACCar1.0 协议一致，帧格式不改）
        // 超范围只由控制层限幅/平滑处理，这里不丢帧
        Chassis_ST.Vx    = (int16_t)(((int16_t)buf[2] << 8) | buf[3]);
        Chassis_ST.Vy    = (int16_t)(((int16_t)buf[4] << 8) | buf[5]);
        Chassis_ST.omega = (int16_t)(((int16_t)buf[6] << 8) | buf[7]);
        g_dbg_uart = port;
    }
    else if (len >= 6 && buf[0] == 0xBB && buf[1] == 0x66) {
        if (buf[2] == 0) {
            // 索引 0：底盘旋转环（角度环），参数 ×1000
            Chassis_Omega_SetGains((float)buf[3] / 1000.0f,
                                   (float)buf[4] / 1000.0f,
                                   (float)buf[5] / 1000.0f);
        } else if (buf[2] == 5) {
            // 索引 5：一次写四轮速度环（连续旋转在线整定用），参数 ×100
            for (int i = 1; i <= Mo_number; i++) {
                Mo_PID[i].Kp = (float)buf[3] / 100;
                Mo_PID[i].Ki = (float)buf[4] / 100;
                Mo_PID[i].Kd = (float)buf[5] / 100;
            }
        } else if (buf[2] < 5) {
            Mo_PID[buf[2]].Kp = (float)buf[3] / 100;
            Mo_PID[buf[2]].Ki = (float)buf[4] / 100;
            Mo_PID[buf[2]].Kd = (float)buf[5] / 100;
        }
        g_dbg_uart = port;
    }
    else if (len == 1) {
        switch (buf[0]) {
            case 'w': Chassis_ST.Vx = 300;  Chassis_ST.Vy = 0;    break;
            case 's': Chassis_ST.Vx = -300; Chassis_ST.Vy = 0;    break;
            case 'a': Chassis_ST.Vy = 300;  Chassis_ST.Vx = 0;    break;
            case 'd': Chassis_ST.Vy = -300; Chassis_ST.Vx = 0;    break;
            case 'q': Chassis_ST.omega = 12;    break;   // 12 RPM(车轮等效) ≈ 0.3 rad/s
            case 'e': Chassis_ST.omega = -12;   break;
            case 'z': Chassis_ST.Vx = 300; Chassis_ST.Vy = 300; break;   // 45° 斜走
            case 'i': g_imu_dbg = !g_imu_dbg; break;                     // 切换姿态调试输出
            case 'c': {                                                  // YAW 闭环开/关
                Chassis_SetYawLoop(!Chassis_GetYawLoop());
                App_ShowModeToast(0);
                char s[24];
                int n = snprintf(s, sizeof(s), "YAW_LOOP:%u\r\n", (unsigned)Chassis_GetYawLoop());
                if (n > 0) HAL_UART_Transmit(port, (uint8_t *)s, (uint16_t)n, 20);
                break;
            }
            case 't': {                                                  // 小陀螺开/关
                Chassis_SetSpin(!Chassis_GetSpin());
                App_ShowModeToast(1);
                char s[24];
                int n = snprintf(s, sizeof(s), "SPIN:%u\r\n", (unsigned)Chassis_GetSpin());
                if (n > 0) HAL_UART_Transmit(port, (uint8_t *)s, (uint16_t)n, 20);
                break;
            }
            case 'm': PID_MAG_RANGE_DBG(); break;                        // 磁力计三轴 min/max
            case 'x': Chassis_ST.Vx = 0; Chassis_ST.Vy = 0; Chassis_ST.omega = 0;
                      Chassis_SetSpin(0); break;   // 完全停车：同时关闭小陀螺
            default: return;
        }
        g_dbg_uart = port;
    }
}

void UART_Data_Read(void)//所有串口统一处理：帧头检测 + 解析
{
    if (rx_flag == 1) {
        rx_flag = 0;
        Rx_Debug(rx_buffer, rx_length, &SERIAL_UART);
        Frame_Parse(rx_buffer, rx_length, &SERIAL_UART);
        HAL_UARTEx_ReceiveToIdle_DMA(&SERIAL_UART, rx_buffer, RX_BUFFER_SIZE);
        __HAL_DMA_DISABLE_IT(SERIAL_UART.hdmarx, DMA_IT_HT);//关闭半满中断
    }
    if (rx1_flag == 1) {
        rx1_flag = 0;
        Rx_Debug(rx1_buffer, rx1_length, &huart1);
        Frame_Parse(rx1_buffer, rx1_length, &huart1);
        HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx1_buffer, RX1_BUFFER_SIZE);
    }
    if (rx5_flag == 1) {
        rx5_flag = 0;
        Rx_Debug(rx5_buffer, rx5_length, &huart5);
        Frame_Parse(rx5_buffer, rx5_length, &huart5);
        HAL_UARTEx_ReceiveToIdle_IT(&huart5, rx5_buffer, sizeof(rx5_buffer));
    }
}

void PID_PFINT(PID_Data * p) {
    /* 只输出这一行速度环数据：同时发 USART2(蓝牙口) 和当前调试口，
     * 保证 VOFA 接哪个口都能看到，且不混入其它调试文本 */
    char s[64];
    int n = snprintf(s, sizeof(s), "%f,%f,%f\n", p->Target, p->Actual, p->Error0);
    if (n <= 0) return;
    HAL_UART_Transmit(&SERIAL_UART, (uint8_t *)s, (uint16_t)n, 20);
    if (g_dbg_uart != &SERIAL_UART) {
        HAL_UART_Transmit(g_dbg_uart, (uint8_t *)s, (uint16_t)n, 20);
    }
}

/* 4 电机同屏对比：目标转速 / 实际转速 / 原始 CNT（下标 1..4） */
void PID_PFINT_ALL(void) {
    /* 四轮对比：T1,A1,T2,A2,T3,A3,T4,A4，每 30ms 一行，FireWater 8 通道 */
    char s[96];
    int n = snprintf(s, sizeof(s),
        "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
        Mo_PID[1].Target, Mo_PID[1].Actual,
        Mo_PID[2].Target, Mo_PID[2].Actual,
        Mo_PID[3].Target, Mo_PID[3].Actual,
        Mo_PID[4].Target, Mo_PID[4].Actual);
    if (n <= 0) return;
    HAL_UART_Transmit(&SERIAL_UART, (uint8_t *)s, (uint16_t)n, 20);
    if (g_dbg_uart != &SERIAL_UART) {
        HAL_UART_Transmit(g_dbg_uart, (uint8_t *)s, (uint16_t)n, 20);
    }
}

/* 航向环调试：目标航向,当前航向,PID输出,阻尼项,最终ω,四轮目标/实际（13 通道） */
void PID_YAW_DBG(void) {
    float tgt, po, pd;
    Chassis_GetYawDebug(&tgt, &po, &pd);
    char s[160];
    int n = snprintf(s, sizeof(s),
        "%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
        tgt, Chassis_GetYawGyro(), po, pd, Chassis_GetOmegaOut(),
        Mo_PID[1].Target, Mo_PID[1].Actual,
        Mo_PID[2].Target, Mo_PID[2].Actual,
        Mo_PID[3].Target, Mo_PID[3].Actual,
        Mo_PID[4].Target, Mo_PID[4].Actual);
    if (n <= 0) return;
    HAL_UART_Transmit(&SERIAL_UART, (uint8_t *)s, (uint16_t)n, 20);
    if (g_dbg_uart != &SERIAL_UART) {
        HAL_UART_Transmit(g_dbg_uart, (uint8_t *)s, (uint16_t)n, 20);
    }
}

/* 同上，但走调试口 USART1（Type-C / COM7），用于台架核对四轮映射 */
void PID_PFINT_ALL_DBG(void) {
    char s[128];
    int n = snprintf(s, sizeof(s),
        "T:%d,%d,%d,%d A:%d,%d,%d,%d D:%d,%d,%d,%d C:%u,%u,%u,%u E:%u\r\n",
        (int)Mo_PID[1].Target, (int)Mo_PID[2].Target,
        (int)Mo_PID[3].Target, (int)Mo_PID[4].Target,
        (int)Mo_PID[1].Actual, (int)Mo_PID[2].Actual,
        (int)Mo_PID[3].Actual, (int)Mo_PID[4].Actual,
        (int)Mo_DbgDuty[1], (int)Mo_DbgDuty[2],
        (int)Mo_DbgDuty[3], (int)Mo_DbgDuty[4],
        (unsigned)Encoder_Read(1), (unsigned)Encoder_Read(2),
        (unsigned)Encoder_Read(3), (unsigned)Encoder_Read(4),
        (unsigned)uart2_err);
    if (n > 0) {
        Dbg_Send_Both(s, (uint16_t)n);
    }
}

/* 磁力计量程输出（用于硬铁校准：三轴 min/max） */
void PID_MAG_RANGE_DBG(void) {
    float mn[3], mx[3];
    ICM20948_GetMagRange(mn, mx);
    char s[128];
    int n = snprintf(s, sizeof(s),
        "MAGR X:%d,%d Y:%d,%d Z:%d,%d\r\n",
        (int)mn[0], (int)mx[0], (int)mn[1], (int)mx[1], (int)mn[2], (int)mx[2]);
    if (n > 0) {
        Dbg_Send_Both(s, (uint16_t)n);
    }
}

/* 姿态调试行（独立输出，不混入上面的速度行；由按键 'i' 开关） */
void PID_IMU_DBG(void) {
    float mx, my, mz, gx, gy, gz;
    ICM20948_GetLastMag(&mx, &my, &mz);
    ICM20948_GetLastGyro(&gx, &gy, &gz);
    char s[128];
    int n = snprintf(s, sizeof(s),
        "IMU R:%d P:%d Y:%d YG:%d L:%u S:%u M:%u MX:%d MY:%d MZ:%d GX:%d GY:%d GZ:%d\r\n",
        (int)(Euler.roll * 10.0f), (int)(Euler.pitch * 10.0f),
        (int)(Euler.yaw * 10.0f), (int)(Chassis_GetYawGyro() * 10.0f),
        (unsigned)Chassis_GetYawLoop(), (unsigned)Chassis_GetSpin(), (unsigned)ICM20948_MagReady(),
        (int)mx, (int)my, (int)mz,
        (int)(gx * 10.0f), (int)(gy * 10.0f), (int)(gz * 10.0f));
    if (n > 0) {
        Dbg_Send_Both(s, (uint16_t)n);
    }

    /* 航向环内部量：目标航向(0.1°)、PID 输出(mrad/s)、角速度阻尼(mrad/s) */
    float yt, yo, yd;
    Chassis_GetYawDebug(&yt, &yo, &yd);
    char sy[48];
    int m = snprintf(sy, sizeof(sy), "YAW T:%d O:%d R:%d\r\n",
                     (int)(yt * 10.0f), (int)(yo * 1000.0f), (int)(yd * 1000.0f));
    if (m > 0) {
        Dbg_Send_Both(sy, (uint16_t)m);
    }
}