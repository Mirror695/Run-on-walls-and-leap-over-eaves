#ifndef ELECT_H
#define ELECT_H

#define ELECT_LEFT1   (ADC_CH8_P00)
#define ELECT_LEFT2   (ADC_CH9_P01)
#define ELECT_RIGHT1  (ADC_CH13_P05)
#define ELECT_RIGHT2  (ADC_CH14_P06)
#define ADC_SPEED    3  // ����ADC�ٶ�ֵ������Ӳ��������

// 函数声明
void elect_init(void);
void elect_mean_filter(void);
float elect_attitude(void);
float range_protect_float(float value, float min_value, float max_value);

// ����ȫ�ֱ���
extern float g_left_math1, g_right_math1, g_left_math2, g_right_math2;
extern float dat_a_x, dat_a_y, dat_a_z;
extern float elect[4];

#endif
