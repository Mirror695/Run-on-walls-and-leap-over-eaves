#ifndef _ELECT_TRACKING_H_
#define _ELECT_TRACKING_H_

#include "zf_common_headfile.h"
#include "control.h"
#include "elect.h"
#include "motor.h"
#include "encoder.h"
#include "attitude.h"

#define ELECT_SAMPLE_PERIOD_MS    5       // 电磁采样周期(ms)
#define SPEED_CONTROL_PERIOD_MS   5       // 速度环控制周期(ms)
#define DIR_CONTROL_PERIOD_MS     10      // 方向环控制周期(ms)

#define BASE_SPEED                240.0f   // 基础速度（编码器脉冲/5ms）
#define TURN_SPEED                120.0f   // 转弯速度
#define STRAIGHT_SPEED            180.0f   // 直道速度

#define ELECT_DEAD_ZONE           0.05f    // 电磁偏差死区
#define TURN_THRESHOLD            0.80f   // 转弯判定阈值
#define CROSSROAD_THRESHOLD       0.95f    // 十字路口判定阈值

extern PID_TypeDef Turn_PID;
extern PID_TypeDef Gyro_PID;
extern PID_TypeDef left_spid;
extern PID_TypeDef right_spid;

extern volatile int32 speed_left;
extern volatile int32 speed_right;
extern volatile float elect_error;
extern volatile uint8 elect_update_flag;
extern volatile uint8 speed_control_flag;
extern volatile uint8 dir_control_flag;

void elect_tracking_init(void);
void elect_tracking_control(void);
void elect_tracking_ISR(void);

#endif
 