#include "hwt101.h"
#include "encoder.h"
#include <string.h>
volatile float angular_velocity_y = 0.0;
volatile float angular_velocity_z = 0.0;
volatile float global_angle,global_omega;//原本偏航角
void ParseAndPrintData(uint8_t *data, uint16_t length) 
{
    if (length == 11)
	{
        uint8_t checksum = CalculateChecksum(data, length - 1, data[1]);
        if (checksum != data[length - 1])
		{
            return;
        }
        if (data[0] == 0x55 && data[1] == 0x53)
		{
            // 数据部分从索引 6 开始，低字节在前，高字节在后
            uint8_t yaw_l = data[6];
            uint8_t yaw_h = data[7];
            int16_t yaw = (int16_t)((yaw_h << 8) | yaw_l);
            // 将解析后的整数值转换为角度
            float angle = ((float)yaw / 32768.0f) * 180.0f;
			if (angle > 135.0f)
			{
				angle -= 360.0f;
			}
			else if (angle < -225.0f)
			{
				angle += 360.0f;
			}
            global_angle = angle;
        }
		else if (data[0] == 0x55 && data[1] == 0x52)
		{
            // 数据部分从索引 6 开始，低字节在前，高字节在后
            uint8_t gyroz_l = data[6];
            uint8_t gyroz_h = data[7];
            int16_t gyroz = (int16_t)((gyroz_h << 8) | gyroz_l);
            // 将解析后的整数值转换为角度
            float omega = ((float)gyroz / 32768.0f) * 2000.0f;
			if (omega > 2000.0f)
			{
				omega -= 4000.0f;
			}
			else if (omega < -2000.0f)
			{
				omega += 4000.0f;
			}
            global_omega = omega;
        }
    }
}
void Uart4_SendByte(uint8_t Byte) 
{
    USART_SendData(UART4, Byte); //将字节数据写入数据寄存器，写入后USART自动生成时序波形
    while (USART_GetFlagStatus(UART4, USART_FLAG_TXE) == RESET); //等待发送完成
}
/***********************************************************
串口发送数组数据函数
***********************************************************/
void Uart4_SendArray(uint8_t *array, uint16_t length) 
{
    for (uint16_t i = 0; i < length; i++)
	{
        Uart4_SendByte(array[i]);
    }
    Uart4_SendByte(0x0D); // 发送回车符
    Uart4_SendByte(0x0A); // 发送换行符
	delay_ms(200);
}
 /***********************************************************
串口接收数据转移函数
***********************************************************/
uint8_t CalculateChecksum(uint8_t *data, uint16_t length, uint8_t type) 
{
    uint8_t checksum = 0;
    for (uint16_t i = 0; i < length; i++)
	{
        checksum += data[i];
    }
    return checksum;
}
void UART4_IRQHandler(void)
{
	static uint8_t rx_buffer[11];
    static uint8_t rx_index = 0;
    static uint8_t state = 0; // 0: 寻找包头，1: 接收数据
	if(USART_GetITStatus(UART4, USART_IT_RXNE) == SET)
	{
		uint8_t data = USART_ReceiveData(UART4);
		if (state == 0)// 寻找包头
		{ 
            if (data == 0x55)
			{
                rx_buffer[0] = data;
                rx_index = 1;
                state = 1;
            }
        }
		else if (state == 1)// 接收数据
		{ 
            rx_buffer[rx_index++] = data;
            if (rx_index == 2 && rx_buffer[1] != 0x53 && rx_buffer[1] != 0x52)// 如果第二字节不是0x53或0x52，则继续寻找下一个0x55
			{ 
                if (rx_buffer[1] == 0x55)
				{
                    rx_index = 1;
                } 
				else
				{
                    state = 0;
                    rx_index = 0;
                }
            }
			else if (rx_index == 11)// 接收到了完整的数据包
			{ 
                ParseAndPrintData(rx_buffer, 11);
                rx_index = 0;
                state = 0; // 重新寻找包头
            }
        }
		USART_ClearITPendingBit(UART4, USART_IT_RXNE);
	}
}

float Integral_bias1=0,Integral_bias2=0;
float Angle_KP=65,Angle_KI=0.3,Angle_KD=65;	   	//角度环参数float Angle_KP=30,Angle_KI=0.017,Angle_KD=30;	
float Aspeed_KP=0.7,Aspeed_KI=0.007,Aspeed_KD=0.7; //角速度环参数

int Angle_PID(float angle,float target)
{
	static float Bias,Pwm,Last_bias;
	 
	Bias=target-angle;
	
	Integral_bias1+=Bias;
	
	Integral_bias1=Xianfu(Integral_bias1,300);
	
	Pwm=Angle_KP*Bias+Angle_KI*Integral_bias1+Angle_KD*(Bias-Last_bias);
	
	Last_bias=Bias;
	
	return Pwm;
}

int Aspeed_PID(float gz,float target)
{ 	
	static float Bias,Pwm,Last_bias;
	
	Bias=target-gz;
	
	Integral_bias2+=Bias;
	
	Integral_bias2=Xianfu(Integral_bias2,500);
	
	Pwm=Aspeed_KP*Bias+Aspeed_KI*Integral_bias2+Aspeed_KD*(Bias-Last_bias);
	
	Last_bias=Bias;
	
	return Pwm;
}
