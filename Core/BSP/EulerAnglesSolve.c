//
// 姿态解算：使用开源 9 轴 AHRS 库 xioTechnologies/Fusion (MIT License)
// https://github.com/xioTechnologies/Fusion
// 算法为 Madgwick 博士论文第 7 章的修订版 AHRS，含加速度/磁干扰自动抑制、
// 陀螺零偏在线估计。输入：加速度(g)、陀螺(°/s)、磁力计(uT)。
// 输出：ZYX 欧拉角(°) 及陀螺 Z 轴角速度(°/s)。
//

#include "EulerAnglesSolve.h"
#include "stm32f4xx_hal.h"
#include "Fusion.h"

EulerAngles Euler = {0};

static FusionAhrs  ahrs;
static FusionBias  gyro_bias;
static uint8_t     fusion_inited = 0;

static void Fusion_Init(void) {
    FusionAhrsInitialise(&ahrs);

    const FusionAhrsSettings settings = {
        .sampleRate            = 50.0f,              // 20ms 更新一次
        .convention            = FusionConventionNwu,
        .gain                  = 0.5f,               // 官方推荐值
        .gyroscopeRange        = 500.0f,             // 与 ICM20948 量程一致(±500°/s)
        .accelerationRejection = 10.0f,              // 越过 10° 忽略加速度计
        .magneticRejection     = 10.0f,              // 越过 10° 忽略磁力计
        .rejectionTimeout      = 5.0f,
    };
    FusionAhrsSetSettings(&ahrs, &settings);

    /* 运行时陀螺零偏估计：静止 3s 后开始缓慢修正温漂 */
    FusionBiasInitialise(&gyro_bias);
    const FusionBiasSettings bias_settings = {
        .sampleRate          = 50.0f,
        .stationaryThreshold = 3.0f,                 // °/s
        .stationaryPeriod    = 3.0f,                 // s
    };
    FusionBiasSetSettings(&gyro_bias, &bias_settings);

    fusion_inited = 1;
}

void EulerSolve(ICM20948_Data_t *DataIn, EulerAngles *Angles) {
    if (DataIn == NULL || Angles == NULL) {
        return;
    }

    if (!fusion_inited) {
        Fusion_Init();
    }

    /* 采样周期（HAL_GetTick 1ms 分辨率） */
    static uint32_t last_tick = 0;
    static uint8_t  first = 1;
    uint32_t now = HAL_GetTick();

    if (first) {
        first = 0;
        last_tick = now;
        return;
    }
    float dt = (now - last_tick) / 1000.0f;
    last_tick = now;
    if (dt <= 0.0f || dt > 0.2f) {
        dt = 0.02f;
    }
    FusionAhrsSetSamplePeriod(&ahrs, dt);

    FusionVector gyro  = {.axis = {DataIn->Gyro_X,  DataIn->Gyro_Y,  DataIn->Gyro_Z}};   // °/s
    FusionVector accel = {.axis = {DataIn->Accel_X, DataIn->Accel_Y, DataIn->Accel_Z}};  // g
    FusionVector mag   = {.axis = {DataIn->Mag_X,   DataIn->Mag_Y,   DataIn->Mag_Z}};    // uT

    /* 陀螺零偏在线补偿 */
    gyro = FusionBiasUpdate(&gyro_bias, gyro);

    /* 磁力计未就绪或无新数据时退化为 6 轴 */
    if (ICM20948_MagReady() &&
        (DataIn->Mag_X != 0.0f || DataIn->Mag_Y != 0.0f || DataIn->Mag_Z != 0.0f)) {
        FusionAhrsUpdate(&ahrs, gyro, accel, mag);
    } else {
        FusionAhrsUpdateNoMagnetometer(&ahrs, gyro, accel);
    }

    const FusionEuler e = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs));
    Angles->roll     = e.angle.roll;
    Angles->pitch    = e.angle.pitch;
    Angles->yaw      = e.angle.yaw;
    Angles->yaw_rate = gyro.axis.z;   // 与 yaw 同号（NWU：逆时针为正）
}
