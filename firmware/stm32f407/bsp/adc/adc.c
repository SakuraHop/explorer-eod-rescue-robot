#include "adc.h"

/******************************************************************
adc初始化
******************************************************************/
void adc_Init(void)
{
	GPIO_InitTypeDef  GPIO_InitStructure;
	
	ADC_CommonInitTypeDef ADC_CommonInitStruct;
	ADC_InitTypeDef ADC_InitStruct;

	RCC_AHB1PeriphClockCmd (RCC_V_GPIO, ENABLE);
	RCC_APB2PeriphClockCmd(RCU_V_ADC, ENABLE);

	GPIO_StructInit(&GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Pin = GPIO_V_O|GPIO_V_2;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_Init(PORT_V, &GPIO_InitStructure);


	ADC_CommonInitStruct.ADC_DMAAccessMode=ADC_DMAAccessMode_Disabled;
	ADC_CommonInitStruct.ADC_Mode=ADC_Mode_Independent;
	ADC_CommonInitStruct.ADC_Prescaler=ADC_Prescaler_Div4;
	ADC_CommonInitStruct.ADC_TwoSamplingDelay=ADC_TwoSamplingDelay_5Cycles;

	ADC_CommonInit(&ADC_CommonInitStruct);

	ADC_StructInit(&ADC_InitStruct);
	ADC_InitStruct.ADC_ContinuousConvMode = DISABLE;
	ADC_InitStruct.ADC_DataAlign=ADC_DataAlign_Right;
	ADC_InitStruct.ADC_ExternalTrigConvEdge=ADC_ExternalTrigConvEdge_None;
	ADC_InitStruct.ADC_NbrOfConversion=1;
	ADC_InitStruct.ADC_Resolution=ADC_Resolution_12b;
	ADC_InitStruct.ADC_ScanConvMode = DISABLE;

	ADC_Init(PORT_ADC, &ADC_InitStruct);

	ADC_Cmd(PORT_ADC, ENABLE);
    ADC_RegularChannelConfig(PORT_ADC, CHANNEL_ADC0, 1, ADC_SampleTime_84Cycles);
    ADC_SoftwareStartConv(PORT_ADC);
}

static uint16_t average[2];

/* Consume one completed conversion per tick; never wait for EOC in TIM7. */
void adc_poll(void)
{
    static uint32_t sum[2];
    static unsigned count[2], channel;
    if (ADC_GetFlagStatus(PORT_ADC, ADC_FLAG_EOC) == RESET) return;
    sum[channel] += ADC_GetConversionValue(PORT_ADC);
    if (++count[channel] == SAMPLES) {
        average[channel] = (uint16_t)(sum[channel] / SAMPLES);
        count[channel] = 0;
        sum[channel] = 0;
    }
    channel ^= 1U;
    ADC_RegularChannelConfig(PORT_ADC, channel ? CHANNEL_ADC2 : CHANNEL_ADC0,
                             1, ADC_SampleTime_84Cycles);
    ADC_SoftwareStartConv(PORT_ADC);
}

/* Voltage relative to 12.6 V, not a calibrated state-of-charge estimate. */
float Get_V_value0(void)
{
    return average[0] * (3.3f * 10.0f * 100.0f / (4095.0f * 12.6f));
}

float Get_V_value2(void)
{
    return average[1] * (3.3f * 10.0f * 100.0f / (4095.0f * 12.6f));
}
