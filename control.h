#ifndef CONTROL_H_
#define CONTROL_H_

// 包含类型定义头文件
#include "zf_common_typedef.h"

//===================== 解决Keil C51兼容性问题 =====================//
// 类型定义已在 zf_common_typedef.h 中提供

//===================== 全局宏定义 =====================//
#define PWM_MAX             5000.0f   // 电机PWM最大限幅

// 位置环(循迹外环)参数限幅
#define POS_PID_MAX_OUT     600       // 位置环最大输出(左右轮速度差)
#define POS_PID_MAX_I       200       // 位置环积分限幅
// 速度环(稳速内环)参数限幅
// [FIX] motor_set内: duty = value * 100, 故 max_out=100 → 100%占空比
//       原值 5000 → 5000*100=500000 严重溢出 PWM_DUTY_MAX(10000)
#define SPEED_PID_MAX_OUT   30        // 速度环最大输出(对应25%占空比)
#define SPEED_PID_MAX_I     1900      // 速度环积分限幅
#define MOTOR_DEAD_ZONE     10

//===================== PID结构体 =====================//
typedef struct
{
    float Kp;   // 比例系数
    float Ki;   // 积分系数
    float Kd;   // 微分系数
    float Kp2;  // 第二比例系数
    
    int32 target;        // 目标值
    float measure;       // 测量值
    float err;           // 当前误差
    float last_err;      // 上一次误差 e(k-1)
    float prev_err;      // 上上次误差 e(k-2)
    float last_f_speed;  // 上一次滤波后的速度
    
    float P;    // 比例项
    float P2;   // 第二比例项
    float I;    // 积分项
    float D;    // 微分项
    float out;  // 总输出

    int16 max_out;  // 输出限幅
    int16 max_i;    // 积分限幅
    float inc_out;  // 增量输出
} PID_TypeDef;

//===================== 全局变量声明 =====================//
extern PID_TypeDef Turn_PID;
extern PID_TypeDef Gyro_PID;   // 位置环PID(循迹)
extern PID_TypeDef left_spid;  // 左轮速度环PID
extern PID_TypeDef right_spid; // 右轮速度环PID

extern volatile int32 speed_left;   // 左轮速度
extern volatile int32 speed_right;  // 右轮速度

extern float elemid;    // 赛道偏差
extern float eleOut_0;  // 赛道偏差环输出值

//===================== 函数声明 =====================//
void PID_Init(PID_TypeDef *pid, float kp, float kp2, float ki, float kd, 
              int16 max_out, int16 max_i);

float PID_Calc(PID_TypeDef *pid, float target, float measure);
void Dual_Loop_Control(void);
void IncPID_Calc(PID_TypeDef *pid, int16 current_speed);
void Calculate_Differential_Drive(void);
void Dir_Control(void);

#endif


