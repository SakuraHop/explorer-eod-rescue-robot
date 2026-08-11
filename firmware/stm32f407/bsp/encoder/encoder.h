#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "stm32f4xx.h"

extern float s_time;
extern float Total_Distance_LU,Total_Distance_RU;

#define PI 3.1415926f              // 圆周率
#define Diameter_85 85.0f          // 轮子直径（单位：mm）
#define Control_Frequency 100.0f   // 编码器读取频率（1ms = 10Hz）
#define EncoderMultiples 4.0f      // 编码器倍频数（4倍频）
#define Encoder_precision 500.0f   // 编码器精度（500线/转）
#define Reduction_Ratio 28.0f      // 减速比（28:1）

void encoder_TIM4_Init(void);
void encoder_TIM5_Init(void);
int Read_Speed(int TIMx);
void Get_Velocity(int encoder_lu,int encoder_ru);
int Position_LU_PID(float position,float target);
int Speed_LU_PI(int Encoder,int Target);
int Position_RU_PID(float position,float target);
int Speed_RU_PI(int Encoder,int Target);
int Xianfu(int value,int Amplitude);

#endif
