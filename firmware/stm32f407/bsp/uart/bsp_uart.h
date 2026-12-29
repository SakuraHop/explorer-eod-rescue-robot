#ifndef __BSP_UART_H__
#define __BSP_UART_H__
 
#include "stm32f4xx.h"

#include "vision_protocol.h"

typedef enum { FRONT, ARM_CAMERA, RESCUE, CAMERA_COUNT } CameraId;
extern volatile VisionSample camera[CAMERA_COUNT];
void camera_reset(CameraId id);

/* Reading SR followed by DR clears the receive and error flags together. */
static inline int uart_receive(USART_TypeDef *port, uint8_t *data)
{
    uint32_t status = port->SR;
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    if (!(status & (USART_SR_RXNE | errors))) return 0;
    *data = (uint8_t)port->DR;
    return (status & errors) ? -1 : 1;
}

void usart1_Init(uint32_t __Baud);
void usart2_Init(uint32_t __Baud);
void usart3_Init(uint32_t __Baud);
void usart6_Init(uint32_t __Baud);
void uart4_Init(uint32_t __Baud);
void uart5_Init(uint32_t __Baud);
void USART1_SendByte(uint8_t Byte);
void USART2_SendByte(uint8_t Byte);
void USART6_SendByte(uint8_t Byte);
#endif
