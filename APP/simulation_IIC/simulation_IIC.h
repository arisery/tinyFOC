/*
 * simulation_IIC.h
 *
 *  Created on: Jun 17, 2025
 *      Author: arisery
 */

#ifndef SIMULATION_IIC_SIMULATION_IIC_H_
#define SIMULATION_IIC_SIMULATION_IIC_H_

#include "main.h"
void Simulate_IIC_GPIO_Init(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin,uint8_t mode);
void delayus(uint32_t us);
void iic_init(void);
void iic_disable(void);
uint8_t  I2C_WriteReg(uint8_t addr,uint8_t reg, uint8_t WriteData);
uint8_t I2C_ReadReg(uint8_t addr,uint8_t reg,uint8_t *data);
#endif /* SIMULATION_IIC_SIMULATION_IIC_H_ */
