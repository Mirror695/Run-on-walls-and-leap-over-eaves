#include "exti.h"
#include "zf_driver_delay.h"
#include "zf_common_headfile.h"

#define EXTI_MAX_PIN  4  // 外部中断最大数量

// 中断处理函数表，用于存储引脚对应的中断回调函数
void (*exti_handler_table[EXTI_MAX_PIN])(void);

/**
 * @brief 引脚枚举转换为数字索引
 * @param pin 外部中断引脚枚举
 * @return 对应的数字索引，无效编号返回错误值
 */
uint8 pin_to_index(gpio_exti_pin_enum pin)
{
	switch(pin)
	{
		case PIN_INT0: return 0;
		case PIN_INT1: return 1;
		case PIN_INT2: return 2;
		case PIN_INT3: return 3;
		default: return EXTI_MAX_PIN;  // ��Ч���ŷ������ֵ
	}
}

/**
 * @brief 绑定中断回调函数
 * @param pin 外部中断引脚
 * @param handler 中断回调函数指针
 */
void exti_bind_handler(gpio_pin_enum pin, void(*handler)(void))
{
	uint8 idx = pin_to_index(pin);
	if(idx < EXTI_MAX_PIN)
	{
		exti_handler_table[idx] = handler;
	}
}

/**
 * @brief 外部中断初始化
 * @param pin 外部中断引脚
 * @param trigger 中断触发方式
 */
void exti_init(gpio_exti_pin_enum pin, EXTI_TRIGGER_enum trigger)
{
	uint8 idx = pin_to_index(pin);

	// 设置引脚为上拉输入模式
	switch(idx)
	{
		case 0: P3M0 &= ~(1<<3); P3M1 |= (1<<3); break;  // INT0 = P3.3
		case 1: P3M0 &= ~(1<<2); P3M1 |= (1<<2); break;  // INT1 = P3.2
		case 2: P3M0 &= ~(1<<1); P3M1 |= (1<<1); break;  // INT2 = P3.1
		case 3: P3M0 &= ~(1<<0); P3M1 |= (1<<0); break;  // INT3 = P3.0
	}

	// 设置中断触发方式
	if(trigger == EXTI_FALLING)
	{
		// 下降沿触发
		if(idx == 0) IT0 = 1;
		if(idx == 1) IT1 = 1;
		if(idx == 2) {
			P3IM0 &= ~(1 << 1);  // INT2 下降沿触发
			P3IM1 |= (1 << 1);
		}
		if(idx == 3) {
			P3IM0 &= ~(1 << 0);  // INT3 下降沿触发
			P3IM1 |= (1 << 0);
		}
	}
	else
	{
		// 上升沿/低电平触发
		if(idx == 0) IT0 = 0;
		if(idx == 1) IT1 = 0;
		if(idx == 2) {
			P3IM0 |= (1 << 1);   // INT2 上升沿触发
			P3IM1 &= ~(1 << 1);
		}
		if(idx == 3) {
			P3IM0 |= (1 << 0);   // INT3 上升沿触发
			P3IM1 &= ~(1 << 0);
		}
	}

	// 打开对应中断使能
	if(idx == 0) EX0 = 1;
	if(idx == 1) EX1 = 1;
	if(idx == 2) EX2 = 1;
	if(idx == 3) EX3 = 1;

	// 开启总中断
	EA = 1;
	
	// 初始化对应中断指针为NULL
	exti_handler_table[idx] = (void (*)(void))0;
}

//--------------------------------------中断函数部分-------------------------------------------------------------------------------------
//INT0 中断
void INT0_ISR(void) interrupt 0
{
	if(exti_handler_table[PIN_INT0] != NULL)
		exti_handler_table[PIN_INT0]();
}

//INT1 中断
void INT1_ISR(void) interrupt 2
{
	if(exti_handler_table[PIN_INT1] != NULL)
		exti_handler_table[PIN_INT1]();
}

//INT2 中断
void INT2_ISR(void) interrupt 10
{
	if(exti_handler_table[PIN_INT2] != NULL)
		exti_handler_table[PIN_INT2]();
}

//INT3 中断
void INT3_ISR(void) interrupt 11
{
	if(exti_handler_table[PIN_INT3] != NULL)
		exti_handler_table[PIN_INT3]();
}
