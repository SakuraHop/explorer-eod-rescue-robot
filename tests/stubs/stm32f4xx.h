/* Only the host test adds this folder to the include path. The production build
 * uses the STM32F4 SPL. Pin mux and clock setup are deliberately not simulated. */
#ifndef TEST_STM32_H
#define TEST_STM32_H
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
enum { DISABLE, ENABLE, RESET = 0, SET = 1, SystemCoreClock = 168000000 };
static uint32_t mask_value;
#define __get_PRIMASK() mask_value
#define __disable_irq() (mask_value = 1U)
#define __set_PRIMASK(mask) (mask_value = (mask))
#define RCC_AHB1PeriphClockCmd(...) ((void)0)
#define RCC_APB1PeriphClockCmd(...) ((void)0)
#define RCC_APB2PeriphClockCmd(...) ((void)0)
#define init_defaults(ptr) memset(ptr, 0, sizeof(*(ptr)))

typedef struct { int GPIO_Mode, GPIO_Pin, GPIO_OType, GPIO_Speed, GPIO_PuPd; } GPIO_InitTypeDef;
enum {
    GPIO_Mode_IN, GPIO_Mode_OUT, GPIO_Mode_AF, GPIO_Mode_AN, GPIO_Speed_50MHz,
    GPIO_Speed_100MHz, GPIO_PuPd_UP, GPIO_PuPd_NOPULL, GPIO_OType_OD, GPIO_OType_PP,
    GPIO_Pin_0 = 1, GPIO_Pin_1 = 2, GPIO_Pin_2 = 4, GPIO_Pin_3 = 8,
    GPIO_Pin_4 = 16, GPIO_Pin_5 = 32, GPIO_Pin_6 = 64, GPIO_Pin_7 = 128,
    GPIO_Pin_8 = 256, GPIO_Pin_9 = 512, GPIO_Pin_10 = 1024, GPIO_Pin_11 = 2048,
    GPIO_Pin_12 = 4096, GPIO_Pin_13 = 8192, GPIO_Pin_14 = 16384, GPIO_Pin_15 = 32768
};
static unsigned keys = 0xffff, outputs = 0xffff;
#define GPIO_StructInit(ptr) init_defaults(ptr)
#define GPIO_Init(port, cfg) ((void)(cfg))
#define GPIO_PinAFConfig(...) ((void)0)
#define GPIO_WriteBit(...) ((void)0)
#define GPIO_SetBits(port, pins) (outputs |= (pins))
#define GPIO_ResetBits(port, pins) (outputs &= ~(pins))
#define GPIO_ReadInputDataBit(port, pin) (keys & (pin))

typedef struct { uint32_t CCR1, CCR2, CCR3, CCR4, count; bool enabled; } MockTimer;
static MockTimer timers[14];
#define TIM1 (&timers[1])
#define TIM2 (&timers[2])
#define TIM3 (&timers[3])
#define TIM4 (&timers[4])
#define TIM5 (&timers[5])
#define TIM6 (&timers[6])
#define TIM7 (&timers[7])
#define TIM9 (&timers[9])
#define TIM10 (&timers[10])
#define TIM11 (&timers[11])
#define TIM13 (&timers[13])
enum { TIM_Channel_1, TIM_Channel_2, TIM_CKD_DIV1, TIM_CounterMode_Up, TIM_OCMode_PWM1, TIM_OutputState_Enable,
       TIM_OCPolarity_High, TIM_OCIdleState_Reset };
typedef struct { int TIM_ClockDivision, TIM_CounterMode, TIM_Period, TIM_Prescaler; } TIM_TimeBaseInitTypeDef;
typedef struct { int TIM_ICFilter, TIM_Channel; } TIM_ICInitTypeDef;
typedef struct {
    int TIM_OCMode, TIM_OCPolarity, TIM_OutputState, TIM_Pulse, TIM_OCIdleState;
} TIM_OCInitTypeDef;
#define TIM_TimeBaseStructInit(ptr) init_defaults(ptr)
#define TIM_OCStructInit(ptr) init_defaults(ptr)
#define TIM_ICStructInit(ptr) init_defaults(ptr)
#define TIM_TimeBaseInit(port, cfg) ((void)(cfg))
#define TIM_ICInit(port, cfg) ((void)(cfg))
#define TIM_OC1Init(port, cfg) ((void)(cfg))
#define TIM_OC2Init TIM_OC1Init
#define TIM_OC3Init TIM_OC1Init
#define TIM_OC4Init TIM_OC1Init
#define TIM_OC1PreloadConfig(...) ((void)0)
#define TIM_OC2PreloadConfig TIM_OC1PreloadConfig
#define TIM_OC3PreloadConfig TIM_OC1PreloadConfig
#define TIM_OC4PreloadConfig TIM_OC1PreloadConfig
#define TIM_EncoderInterfaceConfig(...) ((void)0)
#define TIM_ClearFlag(...) ((void)0)
#define TIM_ClearITPendingBit(...) ((void)0)
#define TIM_ITConfig(...) ((void)0)
#define TIM_CtrlPWMOutputs(...) ((void)0)
#define TIM_ARRPreloadConfig(...) ((void)0)
#define TIM_Cmd(timer, on) ((timer)->enabled = (on))
#define TIM_GetITStatus(timer, flag) ((timer)->enabled)
#define TIM_SetCounter(timer, val) ((timer)->count = (val))
#define TIM_GetCounter(timer) ((timer)->count)
#define TIM_SetCompare1(timer, val) ((timer)->CCR1 = (val))
#define TIM_SetCompare2(timer, val) ((timer)->CCR2 = (val))
#define TIM_SetCompare3(timer, val) ((timer)->CCR3 = (val))
#define TIM_SetCompare4(timer, val) ((timer)->CCR4 = (val))

typedef struct { int ADC_DMAAccessMode, ADC_Mode, ADC_Prescaler, ADC_TwoSamplingDelay; } ADC_CommonInitTypeDef;
typedef struct {
    int ADC_ContinuousConvMode, ADC_DataAlign, ADC_ExternalTrigConvEdge,
        ADC_NbrOfConversion, ADC_Resolution, ADC_ScanConvMode;
} ADC_InitTypeDef;
enum {
    ADC_DMAAccessMode_Disabled, ADC_Mode_Independent, ADC_Prescaler_Div4,
    ADC_TwoSamplingDelay_5Cycles, ADC_DataAlign_Right, ADC_ExternalTrigConvEdge_None,
    ADC_Resolution_12b, ADC_Channel_10 = 10, ADC_Channel_12 = 12
};
static int selected_channel, conversion_ready;
static uint16_t adc_value;
#define ADC_Cmd(...) ((void)0)
#define ADC_CommonInit(cfg) ((void)(cfg))
#define ADC_Init(port, cfg) ((void)(cfg))
#define ADC_StructInit(ptr) init_defaults(ptr)
#define ADC_GetConversionValue(port) adc_value
#define ADC_GetFlagStatus(port, flag) conversion_ready
#define ADC_RegularChannelConfig(port, ch, rank, period) (selected_channel = (ch))
#define ADC_SoftwareStartConv(port) (conversion_ready = 0)

typedef struct {
    uint32_t SR, DR;
    bool tx_busy, tx_enabled;
    unsigned count;
    uint8_t sent[64];
} USART_TypeDef;
static USART_TypeDef ports[7];
#define USART1 (&ports[1])
#define USART2 (&ports[2])
#define USART3 (&ports[3])
#define UART4 (&ports[4])
#define UART5 (&ports[5])
#define USART6 (&ports[6])
typedef struct {
    int USART_BaudRate, USART_HardwareFlowControl, USART_Mode, USART_Parity,
        USART_StopBits, USART_WordLength;
} USART_InitTypeDef;
enum {
    USART_Parity_No, USART_StopBits_1, USART_HardwareFlowControl_None,
    USART_WordLength_8b, USART_Mode_Rx, USART_Mode_Tx, USART_IT_RXNE, USART_IT_TXE,
    USART_SR_RXNE = 32, USART_SR_ORE = 8, USART_SR_NE = 4, USART_SR_FE = 2, USART_SR_PE = 1
};
#define USART_Cmd(...) ((void)0)
#define USART_DeInit(...) ((void)0)
#define USART_ClearFlag(...) ((void)0)
#define USART_StructInit(ptr) init_defaults(ptr)
#define USART_Init(port, cfg) ((void)(cfg))
#define USART_GetFlagStatus(port, flag) (!(port)->tx_busy)
#define USART_GetITStatus(port, flag) ((port)->tx_enabled)
#define USART_ITConfig(port, flag, on) do { if ((flag) == USART_IT_TXE) (port)->tx_enabled = (on); } while (0)
static void USART_SendData(USART_TypeDef *port, uint8_t byte)
{
    assert(!port->tx_busy && port->count < sizeof(port->sent));
    port->sent[port->count++] = byte;
}
#endif
