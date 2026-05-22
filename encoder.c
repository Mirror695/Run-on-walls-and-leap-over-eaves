#include "encoder.h"
#include "zf_driver_gpio.h"
#include "zf_driver_encoder.h"
#include "zf_driver_pit.h"

// 编码器计数值（volatile：中断 ISR 写入，主循环读取）
volatile int32 encoder_left = 0;
volatile int32 encoder_right = 0;

// 编码器定时中断周期（ms）
#define ENCODER_TIMER_PERIOD_MS  5

/**
 * @brief 编码器定时中断回调函数
 *        由 PIT 定时器中断调用，周期性读取编码器脉冲计数
 * @param void
 * @return void
 */
void encoder_timer_isr(void)
{
	int16 left_raw  = encoder_get_count(TIM0_ENCOEDER);
	int16 right_raw = encoder_get_count(TIM3_ENCOEDER);

	// 取绝对值：方向由电机 DIR 引脚控制，编码器只需速度大小
	encoder_left  = (left_raw  < 0) ? (-left_raw)  : left_raw;
	encoder_right = (right_raw < 0) ? (-right_raw) : right_raw;

	// 清零计数器，开始下一周期计数
	encoder_clear_count(TIM0_ENCOEDER);
	encoder_clear_count(TIM3_ENCOEDER);
}

/**
 * @brief 编码器初始化函数
 * @param void
 * @return void
 */
void encoder_init(void)
{
	// 初始化编码器计数器
	encoder_left = 0;
	encoder_right = 0;

	// 直接使用库函数初始化，内部已做 gpio_init
	// 禁止在 encoder_dir_init 之前额外 gpio_init：
	// STC32G 上拉输入模式下，输出锁存=0 会禁用内部上拉，导致编码器读数恒 0
	encoder_dir_init(TIM0_ENCOEDER, ENC_L_B, TIM0_ENCOEDER_P34);
	encoder_dir_init(TIM3_ENCOEDER, ENC_R_B, TIM3_ENCOEDER_P04);
}

/**
 * @brief 编码器定时中断初始化
 *        使用 PIT 定时器周期触发编码器数据采集
 * @param void
 * @return void
 */
void encoder_timer_init(void)
{
	// 使用 TIM1 作为编码器定时中断，周期 2ms
	pit_ms_init(TIM1_PIT, ENCODER_TIMER_PERIOD_MS);
	// 将编码器读取函数注册为 TIM1 中断回调
	tim1_irq_handler = encoder_timer_isr;
}
