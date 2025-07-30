/*
 * User.h
 *
 *  Created on: May 23, 2025
 *      Author: arisery
 */

#ifndef USER_USER_H_
#define USER_USER_H_
#include "main.h"


#define LED1_Pin GPIO_PIN_11
#define LED1_GPIO_Port GPIOB
#define LED1_ON() HAL_GPIO_WritePin(LED1_GPIO_Port,LED1_Pin,GPIO_PIN_SET);
#define LED1_OFF() HAL_GPIO_WritePin(LED1_GPIO_Port,LED1_Pin,GPIO_PIN_RESET);
#define LED1_TOGGLE() HAL_GPIO_TogglePin(LED1_GPIO_Port,LED1_Pin);

#define LED2_Pin GPIO_PIN_12
#define LED2_GPIO_Port GPIOB
#define LED2_ON() HAL_GPIO_WritePin(LED2_GPIO_Port,LED2_Pin,GPIO_PIN_SET);
#define LED2_OFF() HAL_GPIO_WritePin(LED2_GPIO_Port,LED2_Pin,GPIO_PIN_RESET);
#define LED2_TOGGLE() HAL_GPIO_TogglePin(LED2_GPIO_Port,LED2_Pin);


void TIM3_Handle();
void TIM16_Handle();


#endif /* USER_USER_H_ */
