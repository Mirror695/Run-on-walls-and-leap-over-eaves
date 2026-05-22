#include "zf_device_imu660rb.h"  // 包含库头文件
#include "attitude.h"            // 包含自定义头文件

float data_g_x, data_g_y, data_g_z;
float data_a_x, data_a_y, data_a_z;

// 传感器通道宏定义
#define IMU660RB_GYRO_X 0
#define IMU660RB_GYRO_Y 1
#define IMU660RB_GYRO_Z 2
#define IMU660RB_ACC_X  3
#define IMU660RB_ACC_Y  4
#define IMU660RB_ACC_Z  5

// 获取陀螺仪数据
void attitude_imu660rb_get_gyro(void)
{
    data_g_x = imu660rb_gyro_transition(IMU660RB_GYRO_X);
    data_g_y = imu660rb_gyro_transition(IMU660RB_GYRO_Y);
    data_g_z = imu660rb_gyro_transition(IMU660RB_GYRO_Z);
}

// 获取加速度计数据
void attitude_imu660rb_get_acc(void)
{
    data_a_x = imu660rb_acc_transition(IMU660RB_ACC_X);
    data_a_y = imu660rb_acc_transition(IMU660RB_ACC_Y);
    data_a_z = imu660rb_acc_transition(IMU660RB_ACC_Z);
}
