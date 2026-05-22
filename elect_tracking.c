/*
 *                        _oo0oo_
 *                       o8888888o
 *                       88" . "88
 *                       (| -_- |)
 *                       0\  =  /0
 *                     ___/`---'\___
 *                   .' \\|     |// '.
 *                  / \\|||  :  |||// \
 *                 / _||||| -:- |||||- \
 *                |   | \\\  - /// |   |
 *                | \_|  ''\---/''  |_/ |
 *                \  .-\__  '-'  ___/-. /
 *              ___'. .'  /--.--\  `. .'___
 *           ."" '<  `.___\_<|>_/___.' >' "".
 *          | | :  `- \`.;`\ _ /`;.`/ - ` : | |
 *          \  \ `_.   \_ __\ /__ _/   .-` /  /
 *      =====`-.____`.___ \_____/___.-`___.-'=====
 *                        `=---='
 * 
 * 
 *      ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 * 
 *            佛祖保佑     永不宕机     永无BUG
 */
#include "elect_tracking.h"
#include "zf_driver_gpio.h"
#include "elect.h"

// 全局状态变量
volatile float elect_error = 0;       // 电磁传感器计算出的路径偏差
volatile uint8 elect_update_flag = 0; // 电磁数据更新标志
volatile uint8 speed_control_flag = 0; // 速度控制周期到达标志
volatile uint8 dir_control_flag = 0;   // 方向控制周期到达标志

// 电磁传感器滤波缓存（4个通道，5点去极值滤波）
static uint16 elect_filter_buf[4][5];
static uint8 filter_sample_count = 0;

// 电机速度临时存储
static int32 local_speed_left = 0;    // 左轮编码器瞬时速度
static int32 local_speed_right = 0;   // 右轮编码器瞬时速度

// 外部变量声明（陀螺仪/电磁数据）
extern int Gyro_Z;         // 陀螺仪Z轴原始数据
extern float data_g_z;     // 滤波后的角速度值
extern float eleOut_0;     // 最终方向控制输出
extern float elect[4];     // 滤波后的4通道电磁值

extern void Calculate_Differential_Drive(void); // 差速计算函数

/*************************************************
 * @brief 电磁循迹初始化
 * 1. 初始化硬件（ADC）
 * 2. 配置PID参数
 * [FIX] 不再占用 Timer0 — Timer0/Timer3 留给编码器
 *************************************************/
void elect_tracking_init(void)
{
    elect_init(); // 硬件初始化（ADC/GPIO等）

    // 转向环PID（Kp=3.0, Ki=0.02, Kd=0.3, max_out=500, max_i=200）
    PID_Init(&Turn_PID, 3.0f, 0.0f, 0.02f, 0.3f, 500, 200);
    // 角速度环PID
    PID_Init(&Gyro_PID, 1.0f, 0.0f, 0.01f, 0.5f, 150, 50);

    // 右轮速度环
    PID_Init(&right_spid, 0.05f, 0.0f, 0.02f, 0.0f, 25, 1500);
    // 左轮速度环
    PID_Init(&left_spid,  0.05f, 0.0f, 0.02f, 0.0f, 25, 1500);
    left_spid.target  = (int32)BASE_SPEED;
    right_spid.target = (int32)BASE_SPEED;
}

/*************************************************
 * @brief 电磁采样（5点去极值平均滤波）
 * 1. 采集4路电磁各5次
 * 2. 去掉最大最小值，取平均
 * 3. 置 elect_update_flag
 *************************************************/
void elect_samplingISR(void)
{
    uint16 raw[4];
    uint8 i, j;
    uint16 min_val, max_val;
    uint32 sum;

    // 1. 采集4路ADC
    raw[0] = adc_convert(ELECT_LEFT1);
    raw[1] = adc_convert(ELECT_LEFT2);
    raw[2] = adc_convert(ELECT_RIGHT1);
    raw[3] = adc_convert(ELECT_RIGHT2);

    // 2. 存入环形缓冲区
    for (i = 0; i < 4; i++)
    {
        elect_filter_buf[i][filter_sample_count] = raw[i];
    }
    filter_sample_count++;

    // 3. 每5次采样做一次去极值均值滤波
    if (filter_sample_count >= 5)
    {
        filter_sample_count = 0;
        for (i = 0; i < 4; i++)
        {
            min_val = 4095;
            max_val = 0;
            sum = 0;
            for (j = 0; j < 5; j++)
            {
                if (elect_filter_buf[i][j] < min_val) min_val = elect_filter_buf[i][j];
                if (elect_filter_buf[i][j] > max_val) max_val = elect_filter_buf[i][j];
                sum += elect_filter_buf[i][j];
            }
            sum = sum - min_val - max_val;          // 去掉最大最小值
            elect[i] = (float)sum / 3.0f;           // 剩余3个取平均
        }
        elect_update_flag = 1;
    }
}

/*************************************************
 * @brief 电磁偏差计算
 * 调用 elect_attitude() 计算归一化路径偏差
 *************************************************/
float elect_get_filtered(void)
{
    return elect_attitude();
}

/*************************************************
 * @brief 方向控制（位置环 + 角速度环）
 * 1. 用路径偏差 → 目标角速度
 * 2. 陀螺仪反馈 → 角速度闭环
 * 3. 差速分解 → 左右轮目标速度
 *************************************************/
void dir_controlISR(void)
{
    static uint8 dir_timer = 0;

    // 每2次采样执行一次（4ms周期）
    if (++dir_timer >= (DIR_CONTROL_PERIOD_MS / ELECT_SAMPLE_PERIOD_MS))
    {
        dir_timer = 0;

        // 位置环：路径偏差 → 转向量（纯电磁，暂不使用IMU陀螺仪）
        eleOut_0 = PID_Calc(&Turn_PID, 0, elect_error);
        eleOut_0 = range_protect_float(eleOut_0, -5000.0f, 5000.0f);

        // 差速分解
        Calculate_Differential_Drive();
        dir_control_flag = 1;
    }
}

/*************************************************
 * @brief 速度控制（编码器反馈 + 增量PID）
 *************************************************/
void speed_controlISR(void)
{
    // 使用编码器定时中断已采集的计数值（由 encoder_timer_isr 更新）
    local_speed_left  = encoder_left;
    local_speed_right = encoder_right;

    // 增量式PID
    IncPID_Calc(&left_spid,  local_speed_left);
    IncPID_Calc(&right_spid, local_speed_right);

    speed_control_flag = 1;
}

/*************************************************
 * @brief 主控制循环（在 main 的 while(1) 中调用）
 * 1. 更新电磁偏差
 * 2. 双环完成后输出电机
 *************************************************/
void elect_tracking_control(void)
{
    // 1. 若电磁数据更新，计算新偏差
    if (elect_update_flag)
    {
        elect_update_flag = 0;
        elect_error = elect_get_filtered();
    }

    // 2. 双环均完成 → 输出电机
    // [FIX] 传入 PID 输出值 .out，而非结构体地址 &
    if (speed_control_flag && dir_control_flag)
    {
        speed_control_flag = 0;
        dir_control_flag = 0;
        motor_set((int16)left_spid.out, (int16)right_spid.out);
    }
}

/*************************************************
 * @brief 总控制入口
 * 由 main 中 while(1) 每隔 2ms 调用一次
 * 按顺序：采样 → 速度环 → 方向环
 *************************************************/
void elect_tracking_ISR(void)
{
    elect_samplingISR();   // 1. 电磁采样+滤波
    speed_controlISR();    // 2. 编码器+PID速度环
    dir_controlISR();      // 3. 位置环+角速度环+差速（每2次执行一次）

    // 4. 更新电磁偏差
    if (elect_update_flag)
    {
        elect_update_flag = 0;
        elect_error = elect_get_filtered();
    }

    // 5. 速度环完成即输出电机（不等待方向环，避免IMU卡死导致电机无输出）
    if (speed_control_flag)
    {
        speed_control_flag = 0;
        motor_set((int16)left_spid.out, (int16)right_spid.out);
    }
}
