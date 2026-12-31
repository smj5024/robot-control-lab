/* POWSOS 控制板与 MPU6050 的最小硬件接口。 */
#ifndef POWSOS_BOARD_H
#define POWSOS_BOARD_H
#include "stm32f10x.h"

void delay_us(uint16_t duration);
int imu_begin(void);
int imu_sample(int16_t sample[6]);
#endif
