//
// ICM20948 九轴驱动（HAL + I2C2）
// 量程：加速度 ±2g（16384 LSB/g），陀螺仪 ±500°/s（65.5 LSB/(°/s)）
// 磁力计：AK09916，BYPASS 直连，量程 ±4900uT（0.15 uT/LSB）
//

#include "ICM20948.h"
#include "i2c.h"

/* ---- I2C 总线恢复 ---------------------------------------------------------
 * MCU 复位时若 ICM20948 正处于传输中，从机会拉住 SDA，导致 I2C2 死锁
 * （表现：按 RESET 后 IMU 全 0，只有断电重上电才恢复）。
 * 处理：把 PB10/PB11 切成开漏 GPIO，打 9 个 SCL 时钟并补一个 STOP，
 *       再恢复 I2C2 外设。
 * --------------------------------------------------------------------------*/
static void I2C_Bus_Recovery(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance != I2C2) return;

    HAL_I2C_DeInit(hi2c);

    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);   // 先释放 SDA
    for (int i = 0; i < 9; i++) {                          // 9 个时钟清从机移位寄存器
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_Delay(1);
    }
    // 手动 STOP：SCL 高电平期间 SDA 由低变高
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    HAL_Delay(1);

    MX_I2C2_Init();          // 恢复 I2C2 外设
    HAL_Delay(5);
}

/* 磁力计硬铁偏置 + 软铁比例（实测 360° 转圈标定，板级参数）
 * 量程: X -29~0, Y 0~34, Z 9~17  → 中心 (-14.5, 17, 13)
 * 水平半径约 X:14.5 / Y:17，按平均半径做比例归一 */
#define MAG_OFF_X    (-14.5f)
#define MAG_OFF_Y    ( 17.0f)
#define MAG_OFF_Z    ( 13.0f)
#define MAG_SCALE_X  ( 1.086f)
#define MAG_SCALE_Y  ( 0.926f)
#define MAG_SCALE_Z  ( 1.0f)

static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;
static uint8_t mag_ready = 0;
static float last_mag[3] = {0};
static float last_gyro[3] = {0};
static float mag_min[3] = { 1000.0f,  1000.0f,  1000.0f };
static float mag_max[3] = {-1000.0f, -1000.0f, -1000.0f };

void ICM20948_GetMagRange(float *mn, float *mx) {
    for (int i = 0; i < 3; i++) { mn[i] = mag_min[i]; mx[i] = mag_max[i]; }
}

void ICM20948_ResetMagRange(void) {
    for (int i = 0; i < 3; i++) { mag_min[i] = 1000.0f; mag_max[i] = -1000.0f; }
}

void ICM20948_GetLastMag(float *x, float *y, float *z) {
    *x = last_mag[0]; *y = last_mag[1]; *z = last_mag[2];
}

void ICM20948_GetLastGyro(float *x, float *y, float *z) {
    *x = last_gyro[0]; *y = last_gyro[1]; *z = last_gyro[2];
}

static HAL_StatusTypeDef ICM_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val) {
    return HAL_I2C_Mem_Write(hi2c, ICM20948_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

static HAL_StatusTypeDef ICM_SelectBank(I2C_HandleTypeDef *hi2c, uint8_t bank) {
    return ICM_WriteReg(hi2c, ICM_REG_BANK_SEL, bank);
}

static HAL_StatusTypeDef Mag_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val) {
    return HAL_I2C_Mem_Write(hi2c, AK09916_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

static HAL_StatusTypeDef Mag_ReadRegs(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *buf, uint16_t len) {
    return HAL_I2C_Mem_Read(hi2c, AK09916_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

uint8_t ICM20948_MagReady(void) {
    return mag_ready;
}

HAL_StatusTypeDef ICM20948_Init(I2C_HandleTypeDef *hi2c) {
    if (hi2c == NULL) return HAL_ERROR;

    /* bank 0：软复位（若总线死锁则先做总线恢复再重试） */
    if (ICM_SelectBank(hi2c, 0x00) != HAL_OK) {
        I2C_Bus_Recovery(hi2c);
        if (ICM_SelectBank(hi2c, 0x00) != HAL_OK) return HAL_ERROR;
    }
    if (ICM_WriteReg(hi2c, ICM_REG_PWR_MGMT_1, 0x80) != HAL_OK) return HAL_ERROR;
    HAL_Delay(100);

    /* 唤醒 + 自动选择时钟源 */
    if (ICM_WriteReg(hi2c, ICM_REG_PWR_MGMT_1, 0x01) != HAL_OK) return HAL_ERROR;
    /* 加速度、陀螺仪都打开 */
    if (ICM_WriteReg(hi2c, ICM_REG_PWR_MGMT_2, 0x00) != HAL_OK) return HAL_ERROR;
    /* 打开 BYPASS，让 AK09916 直接挂到主 I2C 总线上 */
    if (ICM_WriteReg(hi2c, ICM_REG_INT_PIN_CFG, 0x02) != HAL_OK) return HAL_ERROR;

    /* bank 2：配置量程和 DLPF */
    if (ICM_SelectBank(hi2c, 0x20) != HAL_OK) return HAL_ERROR;
    /* GYRO_CONFIG_1: DLPFCFG=6(0x30) | FS=±500dps(0x02) | DLPF enable(0x01) */
    if (ICM_WriteReg(hi2c, ICM_REG_GYRO_CONFIG_1, 0x33) != HAL_OK) return HAL_ERROR;
    /* ACCEL_CONFIG: DLPFCFG=6(0x30) | FS=±2g(0x00) | DLPF enable(0x01) */
    if (ICM_WriteReg(hi2c, ICM_REG_ACCEL_CONFIG, 0x31) != HAL_OK) return HAL_ERROR;

    /* 回 bank 0 才能读数据 */
    if (ICM_SelectBank(hi2c, 0x00) != HAL_OK) return HAL_ERROR;
    HAL_Delay(50);

    /* 磁力计：软复位 -> 校验 WIA2 -> 100Hz 连续测量 */
    mag_ready = 0;
    Mag_WriteReg(hi2c, AK_REG_CNTL2, 0x01);   /* soft reset */
    HAL_Delay(20);
    uint8_t wia = 0;
    if (Mag_ReadRegs(hi2c, AK_REG_WIA2, &wia, 1) == HAL_OK && wia == 0x09) {
        if (Mag_WriteReg(hi2c, AK_REG_CNTL2, 0x08) == HAL_OK) {  /* 100Hz 连续模式 */
            mag_ready = 1;
        }
    }

    /* 陀螺零偏校准：静止采样 300 次求平均 */
    {
        uint8_t buf[12];
        int32_t sx = 0, sy = 0, sz = 0, n = 0;
        for (int i = 0; i < 300; i++) {
            if (HAL_I2C_Mem_Read(hi2c, ICM20948_ADDR, ICM_REG_ACCEL_XOUT_H,
                                 I2C_MEMADD_SIZE_8BIT, buf, 12, 100) == HAL_OK) {
                sx += (int16_t)((buf[6]  << 8) | buf[7]);
                sy += (int16_t)((buf[8]  << 8) | buf[9]);
                sz += (int16_t)((buf[10] << 8) | buf[11]);
                n++;
            }
            HAL_Delay(1);
        }
        if (n > 0) {
            gyro_bias_x = (float)sx / n / 65.5f;
            gyro_bias_y = (float)sy / n / 65.5f;
            gyro_bias_z = (float)sz / n / 65.5f;
        }
    }

    HAL_Delay(50);
    return HAL_OK;
}

HAL_StatusTypeDef ICM20948_ReadData(I2C_HandleTypeDef *hi2c, ICM20948_Data_t *data) {
    if (hi2c == NULL || data == NULL) return HAL_ERROR;

    uint8_t buf[12];   // 0x2D~0x38：加速度6 + 陀螺仪6

    if (HAL_I2C_Mem_Read(hi2c, ICM20948_ADDR, ICM_REG_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, buf, 12, 100) != HAL_OK) {
        return HAL_ERROR;
    }

    int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t gx = (int16_t)((buf[6] << 8) | buf[7]);
    int16_t gy = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gz = (int16_t)((buf[10] << 8) | buf[11]);

    data->Accel_X = ax / 16384.0f;
    data->Accel_Y = ay / 16384.0f;
    data->Accel_Z = az / 16384.0f;

    data->Gyro_X = gx / 65.5f - gyro_bias_x;
    data->Gyro_Y = gy / 65.5f - gyro_bias_y;
    data->Gyro_Z = gz / 65.5f - gyro_bias_z;

    /* 磁力计：先读 ST1，再读 6 字节，最后读 ST2 释放数据 */
    data->Mag_X = 0.0f;
    data->Mag_Y = 0.0f;
    data->Mag_Z = 0.0f;
    if (mag_ready) {
        uint8_t m[9];
        if (Mag_ReadRegs(hi2c, AK_REG_ST1, m, 9) == HAL_OK) {
            uint8_t st1 = m[0];
            uint8_t st2 = m[8];
            if ((st1 & 0x01) && !(st2 & 0x08)) {   // DRDY 且无溢出
                int16_t mx = (int16_t)(m[2] << 8 | m[1]);
                int16_t my = (int16_t)(m[4] << 8 | m[3]);
                int16_t mz = (int16_t)(m[6] << 8 | m[5]);
                data->Mag_X = (mx * 0.15f - MAG_OFF_X) * MAG_SCALE_X;
                data->Mag_Y = (my * 0.15f - MAG_OFF_Y) * MAG_SCALE_Y;
                data->Mag_Z = (mz * 0.15f - MAG_OFF_Z) * MAG_SCALE_Z;
                last_mag[0] = data->Mag_X;
                last_mag[1] = data->Mag_Y;
                last_mag[2] = data->Mag_Z;
                for (int i = 0; i < 3; i++) {
                    if (last_mag[i] < mag_min[i]) mag_min[i] = last_mag[i];
                    if (last_mag[i] > mag_max[i]) mag_max[i] = last_mag[i];
                }
            }
        }
    }

    last_gyro[0] = data->Gyro_X;
    last_gyro[1] = data->Gyro_Y;
    last_gyro[2] = data->Gyro_Z;

    data->Temp = 0.0f;   // 未读取内置温度

    return HAL_OK;
}
