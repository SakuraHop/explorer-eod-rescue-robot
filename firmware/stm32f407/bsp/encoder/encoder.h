#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "stm32f4xx.h"

extern volatile float odometry_dt;
extern volatile float Total_Distance_LU,Total_Distance_RU;

#define PI 3.1415926f              // 圆周率
#define Diameter_85 85.0f          // 轮子直径（单位：mm）
#define Control_Frequency 1000.0f  // TIM7, 1 ms
#define ENCODER_SAMPLE_S (1.0f / Control_Frequency)
#define EncoderMultiples 4.0f      // 编码器倍频数（4倍频）
#define Encoder_precision 500.0f   // 编码器精度（500线/转）
#define Reduction_Ratio 28.0f      // 减速比（28:1）

void encoder_TIM4_Init(void);
void encoder_TIM5_Init(void);
int Read_Speed(int TIMx);
void Get_Velocity(int encoder_lu,int encoder_ru);
int Position_LU_PID(float position,float target);
int Position_RU_PID(float position,float target);
int Xianfu(int value,int Amplitude);

#endif
