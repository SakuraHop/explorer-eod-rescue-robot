#ifndef ROBOT_HWT101_H
#define ROBOT_HWT101_H

#include "board.h"
#include <stdbool.h>

#define HEADING_MAX_AGE_MS 250U
extern volatile float global_angle, global_omega;
bool heading_fresh(uint32_t now);
void reset_heading_pid(void);
int Angle_PID(float angle, float target);
int Aspeed_PID(float gz, float target);
bool Uart4_SendArray(const uint8_t *array, uint16_t length);
bool Uart4_SendByte(uint8_t byte);

#endif
