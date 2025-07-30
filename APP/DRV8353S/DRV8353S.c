/*
 * DRV8353S.c
 *
 *  Created on: Jun 28, 2025
 *      Author: arisery
 */


#include "DRV8353S.h"

extern SPI_HandleTypeDef hspi3;

uint8_t DRV_Write(uint8_t addr,uint16_t val)
{
	uint8_t ret=0;
	uint16_t Data;
	uint16_t temp=(((uint16_t )addr&0x0f)<<11)|(val&0x3ff);
	 HAL_GPIO_WritePin(SPI3_NSS_GPIO_Port, SPI3_NSS_Pin, GPIO_PIN_RESET);
	 ret= HAL_SPI_TransmitReceive(&hspi3, (uint8_t*)&temp, (uint8_t*)&Data,1, 2);
	 HAL_GPIO_WritePin(SPI3_NSS_GPIO_Port, SPI3_NSS_Pin, GPIO_PIN_SET);
	 return ret;
}
uint8_t DRV_Read(uint8_t addr,uint16_t *Data)
{
	uint8_t ret=0;
	uint16_t temp=(((uint16_t )addr&0x0f)<<11)|0x8000;
	 HAL_GPIO_WritePin(SPI3_NSS_GPIO_Port, SPI3_NSS_Pin, GPIO_PIN_RESET);
	ret= HAL_SPI_TransmitReceive(&hspi3, (uint8_t*)&temp, (uint8_t*)Data,1, 2);
	 HAL_GPIO_WritePin(SPI3_NSS_GPIO_Port, SPI3_NSS_Pin, GPIO_PIN_SET);
	 return ret;
}
