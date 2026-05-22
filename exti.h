#ifndef EXTI_H_
#define EXTI_H_
#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"

/**
 * @brief exti pin 接口枚举
 * 定义了4个外部中断引脚：INT0-INT3
 * 对应STC32G12K128的P3.3, P3.2, P3.1, P3.0
 */
typedef enum
{
	PIN_INT0=0,  // 外部中断0，对应P3.3
	PIN_INT1=1,  // 外部中断1，对应P3.2
	PIN_INT2=2,  // 外部中断2，对应P3.1
	PIN_INT3=3,  // 外部中断3，对应P3.0
}gpio_exti_pin_enum;

/**
 * @brief 中断触发方式枚举
 * 定义了外部中断的三种触发方式
 */
typedef enum
{
	EXTI_FALLING=0,         // 下降沿触发：从高电平变为低电平时触发
	EXTI_RISING=1,          // 上升沿触发：从低电平变为高电平时触发
	EXTI_FALLING_RISING=2,  // 双边沿触发：上升沿和下降沿都触发
}EXTI_TRIGGER_enum;

/**
 * @brief 外部中断初始化函数
 * @param pin 外部中断引脚，使用gpio_exti_pin_enum枚举
 * @param trigger 中断触发方式，使用EXTI_TRIGGER_enum枚举
 * @return void
 * @note 该函数会配置引脚为上拉输入模式，并设置中断触发方式
 * @example exti_init(PIN_INT0, EXTI_FALLING); // 初始化INT0为下降沿触发
 */
void exti_init(gpio_exti_pin_enum pin,EXTI_TRIGGER_enum trigger);

/**
 * @brief 中断回调绑定函数
 * @param pin 外部中断引脚，使用gpio_exti_pin_enum枚举
 * @param handler 中断回调函数指针，格式为void (*)(void)
 * @return void
 * @note 将自定义的中断处理函数绑定到对应引脚的中断
 * @example 
 *   void my_handler(void) { ... }
 *   exti_bind_handler(PIN_INT0, my_handler);
 */
void exti_bind_handler(gpio_exti_pin_enum pin,void (*handler)(void));

#endif
