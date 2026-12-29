#include "hwt101.h"
#include "encoder.h"
#include "bsp_uart.h"
#include <string.h>

volatile float global_angle, global_omega;
static volatile uint32_t angle_ms, rate_ms;
static volatile bool have_angle, have_rate;

bool heading_fresh(uint32_t now)
{
    return have_angle && have_rate &&
           (uint32_t)(now - angle_ms) < HEADING_MAX_AGE_MS &&
           (uint32_t)(now - rate_ms) < HEADING_MAX_AGE_MS;
}

static bool decode_heading(const uint8_t *data)
{
    unsigned i;
    uint8_t sum = 0;
    int16_t raw;
    for (i = 0; i < 10; ++i) sum += data[i];
    if (sum != data[10]) return false;
    raw = (int16_t)(data[6] | ((uint16_t)data[7] << 8));
    if (data[1] == 0x53) {
        /* Use the original route's continuous interval around -180 degrees. */
        float angle = raw * (180.0f / 32768.0f);
        global_angle = angle > 135.0f ? angle - 360.0f : angle;
        angle_ms = robot_ms;
        have_angle = true;
    } else {
        global_omega = raw * (2000.0f / 32768.0f);
        rate_ms = robot_ms;
        have_rate = true;
    }
    return true;
}

bool Uart4_SendByte(uint8_t byte)
{
    uint32_t budget = SystemCoreClock / 1000U;
    while (USART_GetFlagStatus(UART4, USART_FLAG_TXE) == RESET) {
        if (!--budget) return false;
    }
    USART_SendData(UART4, byte);
    return true;
}

bool Uart4_SendArray(const uint8_t *array, uint16_t length)
{
    uint16_t i;
    for (i = 0; i < length; ++i) {
        if (!Uart4_SendByte(array[i])) return false;
    }
    if (!Uart4_SendByte(0x0D) || !Uart4_SendByte(0x0A)) return false;
    delay_ms(200);
    return true;
}

void UART4_IRQHandler(void)
{
    static uint8_t frame[11], used;
    uint8_t byte;
    int received = uart_receive(UART4, &byte);
    if (received < 0) used = 0;
    if (received <= 0) return;
    frame[used++] = byte;
    while (used) {
        if (frame[0] == 0x55 && (used == 1 || frame[1] == 0x52 || frame[1] == 0x53)) {
            if (used < sizeof(frame)) return;
            if (decode_heading(frame)) {
                used = 0;
                return;
            }
        }
        --used;
        memmove(frame, frame + 1, used);
    }
}

static float Integral_bias1, Integral_bias2;
static float previous_angle, previous_rate;

void reset_heading_pid(void)
{
    Integral_bias1 = Integral_bias2 = 0.0f;
    previous_angle = previous_rate = 0.0f;
}

static float clamp_integral(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

float Angle_KP=65,Angle_KI=0.3,Angle_KD=65;	   	//角度环参数float Angle_KP=30,Angle_KI=0.017,Angle_KD=30;	
float Aspeed_KP=0.7,Aspeed_KI=0.007,Aspeed_KD=0.7; //角速度环参数

int Angle_PID(float angle,float target)
{
	float Bias,Pwm;
	 
	Bias=target-angle;
	
	Integral_bias1+=Bias;
	
	Integral_bias1=clamp_integral(Integral_bias1,300);
	
	Pwm=Angle_KP*Bias+Angle_KI*Integral_bias1+Angle_KD*(Bias-previous_angle);
	
	previous_angle=Bias;
	
	return Pwm;
}

int Aspeed_PID(float gz,float target)
{ 	
	float Bias,Pwm;
	
	Bias=target-gz;
	
	Integral_bias2+=Bias;
	
	Integral_bias2=clamp_integral(Integral_bias2,500);
	
	Pwm=Aspeed_KP*Bias+Aspeed_KI*Integral_bias2+Aspeed_KD*(Bias-previous_rate);
	
	previous_rate=Bias;
	
	return Pwm;
}
