#include "elect.h"
#include "zf_common_headfile.h"
// ȫ�ֱ�������
// ��elect.c�ж���ȫ�ֱ���
float g_left_math1 = 0, g_right_math1 = 0, g_left_math2 = 0, g_right_math2 = 0;
float dat_a_x = 0, dat_a_y = 0, dat_a_z = 0;
float elect[4] = {0};

// ��������ʼ��
void elect_init(void) {
    adc_init(ELECT_LEFT1, ADC_12BIT);
    adc_init(ELECT_RIGHT1, ADC_12BIT);
		adc_init(ELECT_LEFT2, ADC_12BIT);
    adc_init(ELECT_RIGHT2, ADC_12BIT);
}


float range_protect_float(float value, float min_value, float max_value)
{
    return (value > max_value) ? max_value : ((value < min_value) ? min_value : value);
}
// ����λ��ƫ��
// �޸��﷨����
float elect_attitude(void) {
    float scaled_err;
    float numerator, denominator;
    numerator = ((elect[0] - elect[3]) + (elect[1] - elect[2])) * 10000.0f; // ? �޸�����
    denominator = (elect[0]+elect[3])+abs((elect[1]-elect[2]))+1;
    scaled_err = numerator / denominator;
    scaled_err = range_protect_float(scaled_err, -10000, 10000);//���ƫ��ֵ��Χ��-10000-10000.���޸�
    return scaled_err;
}
