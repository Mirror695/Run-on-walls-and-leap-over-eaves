#ifndef ATTITUDE_H
#define ATTITUDE_H

// 只保留声明
unsigned char imu660rb_init(void);
void attitude_imu660rb_get_acc(void);
void attitude_imu660rb_get_gyro(void);

// 全局变量声明
extern float data_g_x, data_g_y, data_g_z;
extern float data_a_x, data_a_y, data_a_z;

#endif
