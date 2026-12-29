#include "key.h"
#include "board.h"

int sure=0, key_count=0;

/******************************************************************
按键初始化
******************************************************************/
void key_Init()
{
	GPIO_InitTypeDef GPIO_InitStructure;	

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE,ENABLE);
	
	GPIO_StructInit(&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin           = GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_4;
	GPIO_InitStructure.GPIO_Mode          = GPIO_Mode_IN;
	GPIO_InitStructure.GPIO_Speed         = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_PuPd          = GPIO_PuPd_UP;
	
	GPIO_Init(GPIOE,&GPIO_InitStructure);
}
/* One event per debounced release. Holding a key must not stall the route. */
static int released(unsigned index, uint16_t pin)
{
    static uint8_t raw[3], stable[3];
    static uint32_t changed[3];
    uint8_t down = GPIO_ReadInputDataBit(GPIOE, pin) == 0;
    uint32_t now = robot_ms;
    if (down != raw[index]) {
        raw[index] = down;
        changed[index] = now;
    }
    if (stable[index] != down && (uint32_t)(now - changed[index]) >= 20U) {
        stable[index] = down;
        return !down;
    }
    return 0;
}

void key_add(void)
{
    if (released(0, GPIO_Pin_4) && key_count < 5) ++key_count;
}

void key_subtract(void)
{
    if (released(1, GPIO_Pin_2) && key_count > 0) --key_count;
}

void key_sure(void)
{
    if (released(2, GPIO_Pin_3)) sure = 1;
}
