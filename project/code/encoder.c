#include "zf_common_headfile.h"

float speedget[4];

void count_get(void)
{
    // 轮序: 0右前 1左前 2左后 3右后
    speedget[0] = encoder_get_count(encode_1);
    speedget[1] = -encoder_get_count(encode_2);
    speedget[2] = -encoder_get_count(encode_3);
    speedget[3] = encoder_get_count(encode_4);

    encoder_clear_count(QTIMER1_ENCODER1);
    encoder_clear_count(QTIMER2_ENCODER1);
    encoder_clear_count(QTIMER3_ENCODER1);
    encoder_clear_count(QTIMER3_ENCODER2);
}
