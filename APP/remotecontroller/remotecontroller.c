/*
 * remotecontroller.c
 *
 *  Created on: Sep 1, 2025
 *      Author: arisery
 */


#include "remotecontroller.h"
#include "string.h"
#include "stm32G4xx.h"
#include "stdint.h"
#define RC_CHANNAL_ERROR_VALUE 700
extern UART_HandleTypeDef uart_DBUS;
extern DMA_HandleTypeDef hdma_rx_DBUS;
uint8_t SBUS_rx_buf[SBUS_RX_BUF_NUM] = { 0 },RC_RawData[30];
 
uint16_t RC_ChannelData[20];
float RC_Data[10];//用于归一化处理，全部归一到-100~100
uint16_t this_time_rx_len = 0;
void UART_IDLE_DMA_Init()
{

	/* 	HAL_DMAEx_MultiBufferStart(&hdma_rx_DBUS, (uint32_t) &uart_DBUS.Instance->DR,
	 (uint32_t) &SBUS_rx_buf[0], (uint32_t) &SBUS_rx_buf[1], 36);
	 */
	__HAL_UART_ENABLE_IT(&uart_DBUS, UART_IT_IDLE);
//	__HAL_DMA_ENABLE(&hdma_rx_DBUS);
	HAL_UART_Receive_DMA(&uart_DBUS, (uint8_t*) &SBUS_rx_buf[0], 36);


}
void HAL_UART_IdleCpltCallback(UART_HandleTypeDef *huart)
{


	if (huart == &uart_DBUS)
	{
		HAL_UART_DMAStop(huart);
		this_time_rx_len = 36 - __HAL_DMA_GET_COUNTER(&hdma_rx_DBUS);

		if (this_time_rx_len == 25)
		{
			memcpy(RC_RawData,SBUS_rx_buf,25);
			//SBUS_TO_RC(&SBUS_rx_buf[0], &rc_ctrl);
			SBUS_Parse_Data();
		}

		//UART_Start_Receive_DMA(&uart_DBUS,(uint8_t*)&SBUS_rx_buf[0][0],36);

		__HAL_UART_CLEAR_IDLEFLAG(&uart_DBUS);
		HAL_UART_Receive_DMA(huart, (uint8_t*) &SBUS_rx_buf[0], 36);
	}

}
#define SBUS_SIGNAL_OK 0x01
#define SBUS_SIGNAL_LOST 0x02
#define SBUS_SIGNAL_FAILSAFE 0x03
uint8_t failsafe_status;
uint16_t RC_FailCount;
uint8_t SBUS_Parse_Data(void)
{
	RC_ChannelData[0] = ((RC_RawData[1] | RC_RawData[2] << 8) & 0x07FF);
	RC_ChannelData[1] = ((RC_RawData[2] >> 3 | RC_RawData[3] << 5) & 0x07FF);
	RC_ChannelData[2] = ((RC_RawData[5] >> 1 | RC_RawData[6] << 7) & 0x07FF);//ch2和CH3是反的
	RC_ChannelData[3] = ((RC_RawData[3] >> 6 | RC_RawData[4] << 2 | RC_RawData[5] << 10) & 0x07FF);
	RC_ChannelData[4] = ((RC_RawData[6] >> 4 | RC_RawData[7] << 4) & 0x07FF);
	RC_ChannelData[5] = ((RC_RawData[7] >> 7 | RC_RawData[8] << 1 | RC_RawData[9] << 9) & 0x07FF);
	RC_ChannelData[6] = ((RC_RawData[9] >> 2 | RC_RawData[10] << 6) & 0x07FF);
	RC_ChannelData[7] = ((RC_RawData[10] >> 5 | RC_RawData[11] << 3) & 0x07FF);
	RC_ChannelData[8] = ((RC_RawData[12] | RC_RawData[13] << 8) & 0x07FF);
	RC_ChannelData[9] = ((RC_RawData[13] >> 3 | RC_RawData[14] << 5) & 0x07FF);

//	RC_ChannelData[10] = ((RC_RawData[14] >> 6 | RC_RawData[15] << 2 | RC_RawData[16] << 10) & 0x07FF);
//	RC_ChannelData[11] = ((RC_RawData[16] >> 1 | RC_RawData[17] << 7) & 0x07FF);
//	RC_ChannelData[12] = ((RC_RawData[17] >> 4 | RC_RawData[18] << 4) & 0x07FF);
//	RC_ChannelData[13] = ((RC_RawData[18] >> 7 | RC_RawData[19] << 1 | RC_RawData[20] << 9) & 0x07FF);
//	RC_ChannelData[14] = ((RC_RawData[20] >> 2 | RC_RawData[21] << 6) & 0x07FF);
//	RC_ChannelData[15] = ((RC_RawData[21] >> 5 | RC_RawData[22] << 3) & 0x07FF);

// 安全检测，检测是否失联或者数据错误
// Security detection to check for lost connections or data errors
	failsafe_status = SBUS_SIGNAL_OK;
	if (RC_RawData[23] & (1 << 2))
	{
		failsafe_status = SBUS_SIGNAL_LOST;
		RC_FailCount++;

	}
	else if (RC_RawData[23] & (1 << 3))
	{
		failsafe_status = SBUS_SIGNAL_FAILSAFE;
		RC_FailCount++;

	}
	for(uint8_t i=0;i<CHANNEL_NUM;i++)
	{
		if(RC_ChannelData[i]>CHANNEL_VALUE_MAX||RC_ChannelData[i]<CHANNEL_VALUE_MIN)
		{
			failsafe_status = SBUS_SIGNAL_FAILSAFE;
			RC_FailCount++;
			break;
		}
	}
	if(failsafe_status == SBUS_SIGNAL_OK)
	{
		float ChannelFactor=(float)(CHANNEL_VALUE_MAX-CHANNEL_VALUE_MID)/100;
		for (uint8_t var = 0; var < CHANNEL_NUM; var++)
		{
			RC_Data[var]=(RC_ChannelData[var]-CHANNEL_VALUE_MID)/ChannelFactor;
		}
	}
	return failsafe_status;
}
