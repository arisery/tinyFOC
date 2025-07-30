/*
 * DRV8353S.h
 *
 *  Created on: Jun 28, 2025
 *      Author: arisery
 */

#ifndef DRV8353S_DRV8353S_H_
#define DRV8353S_DRV8353S_H_

#include "main.h"

uint8_t DRV_Write(uint8_t addr,uint16_t val);
uint8_t DRV_Read(uint8_t addr,uint16_t *Data);

#endif /* DRV8353S_DRV8353S_H_ */
