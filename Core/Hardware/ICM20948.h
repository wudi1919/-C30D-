//
// ICM20948 九轴驱动（三轴加速度 + 三轴陀螺 + AK09916 三轴磁力计）
// HAL + I2C2，磁力计通过 BYPASS 模式直接访问（从机地址 0x0C）
//

#ifndef BLUETOOTH_MACCAR_ICM20948_H
#define BLUETOOTH_MACCAR_ICM20948_H

#include "stm32f4xx_hal.h"

#define ICM20948_ADDR        (0x68 << 1)
#define AK09916_ADDR         (0x0C << 1)

/* bank 0 */
#define ICM_REG_BANK_SEL     0x7F
#define ICM_REG_PWR_MGMT_1   0x06
#define ICM_REG_PWR_MGMT_2   0x07
#define ICM_REG_INT_PIN_CFG  0x0F
#define ICM_REG_ACCEL_XOUT_H 0x2D
/* bank 2 */
#define ICM_REG_GYRO_CONFIG_1 0x01
#define ICM_REG_ACCEL_CONFIG  0x14

/* AK09916 寄存器 */
#define AK_REG_WIA2          0x01
#define AK_REG_ST1           0x10
#define AK_REG_HXL           0x11
#define AK_REG_ST2           0x18
#define AK_REG_CNTL2         0x31

typedef struct {
    float Accel_X;  // 加速度 (g)
    float Accel_Y;
    float Accel_Z;
    float Gyro_X;   // 角速度 (°/s，已扣除上电零偏)
    float Gyro_Y;
    float Gyro_Z;
    float Mag_X;    // 磁力计 (uT)，未初始化成功时全 0
    float Mag_Y;
    float Mag_Z;
    float Temp;     // 温度 (℃，未启用内置温度读取，保留字段)
} ICM20948_Data_t;

HAL_StatusTypeDef ICM20948_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef ICM20948_ReadData(I2C_HandleTypeDef *hi2c, ICM20948_Data_t *data);
uint8_t            ICM20948_MagReady(void);
void               ICM20948_GetLastMag(float *x, float *y, float *z);
void               ICM20948_GetLastGyro(float *x, float *y, float *z);
void               ICM20948_GetMagRange(float *mn, float *mx);
void               ICM20948_ResetMagRange(void);

#endif //BLUETOOTH_MACCAR_ICM20948_H
