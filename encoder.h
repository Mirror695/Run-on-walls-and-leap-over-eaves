#ifndef ENCODER_H_
#define ENCODER_H_

#include "zf_common_headfile.h"

// 编码器引脚定义
#define ENC_L_A   IO_P34  // 左编码器A相 - LSB
#define ENC_L_B   IO_P35  // 左编码器B相 - DSR
#define ENC_R_A   IO_P05  // 右编码器A相 - LSB
#define ENC_R_B   IO_P03  // 右编码器方向引脚 DIR（参考E03_01 demo）

// 左编码器计数值（由定时中断 ISR 更新，主循环读取）
extern volatile int32 encoder_left;
// 右编码器计数值（由定时中断 ISR 更新，主循环读取）
extern volatile int32 encoder_right;

// 编码器初始化函数
void encoder_init(void);
// 编码器定时中断回调（由 PIT 定时器调用）
void encoder_timer_isr(void);
// 编码器定时中断初始化（配置 PIT 定时器）
void encoder_timer_init(void);

#endif