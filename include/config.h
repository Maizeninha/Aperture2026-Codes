#ifndef __CONFIG_H__
#define __CONFIG_H__

#define LUT_NUM 200
#define ROBOT 0 // 0: Tico, 1: Teco

// #define CALIBRATION
// #define DEBUG

#if ROBOT==0
    float motor_1_lut[LUT_NUM] = {};
    float motor_2_lut[LUT_NUM] = {};
    float motor_3_lut[LUT_NUM] = {};
    float motor_4_lut[LUT_NUM] = {};
#endif
#if ROBOT==1
    float motor_1_lut[LUT_NUM] = {};
    float motor_2_lut[LUT_NUM] = {};
    float motor_3_lut[LUT_NUM] = {};
    float motor_4_lut[LUT_NUM] = {};
#endif


#endif