/*
 * remotecontroller.h
 *
 *  Created on: Sep 1, 2025
 *      Author: arisery
 */

#ifndef REMOTECONTROLLER_H_
#define REMOTECONTROLLER_H_

#include "main.h"

#define uart_DBUS huart1

#define hdma_rx_DBUS	hdma_usart1_rx
#define uart_user huart1

#define SBUS_RX_BUF_NUM 36u
#define CH0 0
#define CH1 1
#define CH2 3
#define CH3 2
#define CH5 4
#define CH6 5
#define CH7 6
#define CH8 7
#define CH9 8
#define CH10 9
#define switch_ch1 CH5
#define switch_ch2 CH6
#define switch_ch3 CH7
#define switch_ch4 CH8
#define switch_up 200
#define switch_mid 1000
#define switch_down 1800
#define CHANNEL_VALUE_MAX 1800
#define CHANNEL_VALUE_MIN 200
#define CHANNEL_VALUE_MID 1000

#define DEAD_ZONE 30
#define CHANNEL_NUM 10
void UART_IDLE_DMA_Init();
void HAL_UART_IdleCpltCallback(UART_HandleTypeDef *huart);
uint8_t SBUS_Parse_Data(void);
#endif /* REMOTECONTROLLER_REMOTECONTROLLER_H_ */
