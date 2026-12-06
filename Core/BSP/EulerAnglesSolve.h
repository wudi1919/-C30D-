//
// 姿态解算
//

#ifndef BLUETOOTH_MACCAR1_0_EULER_ANGLES_SOLVING_H
#define BLUETOOTH_MACCAR1_0_EULER_ANGLES_SOLVING_H
#include "ICM20948.h"
#define RAD_TO_DEG 57.295779513f  // 弧度转角度系数 (180 / PI)
typedef struct {
    float pitch;
    float roll;
    float yaw;
    float yaw_rate;   // 陀螺 Z 轴角速度(°/s)，与 yaw 同号（NWU：逆时针为正）
}EulerAngles;

extern EulerAngles Euler;

void EulerSolve(ICM20948_Data_t*DataIn, EulerAngles*Angles);
#endif //BLUETOOTH_MACCAR1_0_EULER_ANGLES_SOLVING_H
