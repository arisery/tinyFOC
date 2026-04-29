/*
 * MT6701.c
 *
 *  Created on: Sep 3, 2025
 *      Author: arisery
 */


#include "MT6701.h"



void MT6701_Init(void)
{
   iic_init();
}
uint16_t MT6701_Read()
{
   uint8_t Angle[2],ret=0;
   uint16_t rawagnle=0;
   ret += I2C_ReadReg(0x06 << 1, 0x03, &Angle[0]);
   ret += I2C_ReadReg(0x06 << 1, 0x04, &Angle[1]);
   rawagnle = ((uint16_t) Angle[0] << 6) | ((uint16_t) Angle[1] >> 2);
   return rawagnle;
}
