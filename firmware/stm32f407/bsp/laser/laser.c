#include "laser.h"

static volatile uint16_t remaining_ms;

void laser_off(void)
{
    GPIO_SetBits(GPIOE, GPIO_Pin_0);
    remaining_ms = 0;
}

void laser_pulse(void)
{
    remaining_ms = 800; // TIM2 nominal interval: 8 x 100 ms
    GPIO_ResetBits(GPIOE, GPIO_Pin_0);
}

void laser_tick(void)
{
    if (remaining_ms && --remaining_ms == 0) laser_off();
}


/******************************************************************
红激光初始化
******************************************************************/
void laser_Init()
{
	GPIO_InitTypeDef GPIO_InitStructure;	

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE,ENABLE);

	GPIO_StructInit(&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin           = GPIO_Pin_0;
	GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType         = GPIO_OType_OD;
	GPIO_SetBits(GPIOE, GPIO_Pin_0); // inactive before switching pin mode
	GPIO_Init(GPIOE,&GPIO_InitStructure);
	
	GPIO_SetBits(GPIOE, GPIO_Pin_0);
}
/******************************************************************
瞄准器舵机初始化
******************************************************************/
void laser_servo_Init(u16 arr,u16 psc)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef  TIM_OCInitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM13,ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource6,GPIO_AF_TIM13); 
	
	TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
	TIM_TimeBaseStructure.TIM_Period = arr;
	TIM_TimeBaseStructure.TIM_Prescaler = psc;
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; 
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; 
	TIM_TimeBaseInit(TIM13, &TIM_TimeBaseStructure); 

	TIM_OCStructInit(&TIM_OCInitStructure);
 	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1; 
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; 
	TIM_OCInitStructure.TIM_Pulse = 0; 
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;   
	TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;   
	
	TIM_OC1Init(TIM13, &TIM_OCInitStructure); 
	
	TIM_OC1PreloadConfig(TIM13, TIM_OCPreload_Enable);

	
	TIM_Cmd(TIM13, ENABLE);
}
