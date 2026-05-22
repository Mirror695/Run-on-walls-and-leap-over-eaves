#include "motor.h"
#include "zf_driver_pwm.h"

#include "zf_common_headfile.h"
#include "zf_driver_gpio.h"
#include "zf_driver_pwm.h"

// 电机使能引脚定义
#define MOTOR_L_EN IO_P61  // 左电机使能
#define MOTOR_R_EN IO_P65  // 右电机使能

// 电机PWM通道定义
#define DIR_L               (IO_P64 ) 
#define PWM_L               (PWMA_CH4P_P66)
#define DIR_R               (IO_P60 ) 
#define PWM_R               (PWMA_CH2P_P62)

//#define MAX_DUTY            (50)   // 最大 MAX_DUTY% 占空比

/**
 * @brief 电机初始化函数
 * @param void
 * @return void
 */
void motor_init(void)
{
    // 初始化电机使能引脚
    gpio_init(MOTOR_L_EN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(MOTOR_R_EN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    
    // 初始化PWM和方向引脚
    gpio_init(DIR_L, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(PWM_L, 17000, 0);
    
    gpio_init(DIR_R, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(PWM_R, 17000, 0);
}

/**
 * @brief 电机控制函数
 * @param left 左电机速度（正值为正转，负值为反转）
 * @param right 右电机速度（正值为正转，负值为反转）
 * @return void
 */
void motor_set(int16 left, int16 right)
{
    // 左电机控制
    if(left > 0)
    {
        // 正转：正转通道输出速度，反转通道输出0
        gpio_set_level(DIR_L, GPIO_HIGH);
        pwm_set_duty(PWM_L, left * (PWM_DUTY_MAX / 100));
    }
    else
    {
        // 反转
        gpio_set_level(DIR_L, GPIO_LOW);
        pwm_set_duty(PWM_L, (-left) * (PWM_DUTY_MAX / 100));
    }

    // 右电机控制
    if(right > 0)
    {
        // 正转
        gpio_set_level(DIR_R, GPIO_HIGH);
        pwm_set_duty(PWM_R, right * (PWM_DUTY_MAX / 100));
    }
    else
    {
        // 反转
        gpio_set_level(DIR_R, GPIO_LOW);
        pwm_set_duty(PWM_R, (-right) * (PWM_DUTY_MAX / 100));
    }
}

/**
 * @brief 电机休眠函数
 * @param void
 * @return void
 */
void motor_sleep(void)
{
    // 停止所有电机
    motor_set(0, 0);
    
    // 禁用电机驱动（设置使能引脚为低电平）
    gpio_low(MOTOR_L_EN);
    gpio_low(MOTOR_R_EN);
}

/**
 * @brief 前进
 * @param speed 速度（0-100）
 * @return void
 */
void motor_forward(uint16 speed)
{
    motor_set(speed, speed);
}

/**
 * @brief 后退
 * @param speed 速度（0-100）
 * @return void
 */
void motor_backward(uint16 speed)
{
    motor_set(-speed, -speed);
}

/**
 * @brief 左转
 * @param speed 基础速度（0-100）
 * @return void
 */
void motor_turn_left(uint16 speed)
{
    // 右电机速度快于左电机
    motor_set(speed * 0.5, speed);
}

/**
 * @brief 右转
 * @param speed 基础速度（0-100）
 * @return void
 */
void motor_turn_right(uint16 speed)
{
    // 左电机速度快于右电机
    motor_set(speed, speed * 0.5);
}

/**
 * @brief 原地转向
 * @param speed 速度（0-100）
 * @return void
 */
void motor_turn_around(uint16 speed)
{
    // 左电机反转，右电机正转
    motor_set(-speed, speed);
}
