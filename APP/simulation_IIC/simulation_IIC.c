/*
 * simulation_IIC.c
 *
 *  Created on: Jun 17, 2025
 *      Author: arisery
 */


#include "simulation_IIC.h"
#include "stm32g4xx_hal_gpio.h"
#include "stm32g4xx_hal_spi.h"
#include "tinyprintf.h"
#define BOOL unsigned char
#define SCL_PORT     GPIOA
#define SDA_PORT     GPIOA

#define __IIC_SCL_PIN    GPIO_PIN_5
#define __IIC_SDA_PIN    GPIO_PIN_7

#define INPUT_SET 0
#define OUTPUT_SET 1
#define __IIC_SCL_H() HAL_GPIO_WritePin(SCL_PORT, __IIC_SCL_PIN,GPIO_PIN_SET);
#define __IIC_SCL_L() HAL_GPIO_WritePin(SCL_PORT, __IIC_SCL_PIN,GPIO_PIN_RESET);

#define __IIC_SDA_H() HAL_GPIO_WritePin(SDA_PORT, __IIC_SDA_PIN,GPIO_PIN_SET);
#define __IIC_SDA_L() HAL_GPIO_WritePin(SDA_PORT, __IIC_SDA_PIN,GPIO_PIN_RESET);

#define __IIC_SDA_READ() HAL_GPIO_ReadPin(SDA_PORT, __IIC_SDA_PIN)

#define __IIC_SDA_DIR_IN() Simulate_IIC_GPIO_Init(SDA_PORT, __IIC_SDA_PIN, INPUT_SET);
#define __IIC_SDA_DIR_OUT() Simulate_IIC_GPIO_Init(SDA_PORT, __IIC_SDA_PIN, OUTPUT_SET);

#define __IIC_SCL_DIR_IN() 	Simulate_IIC_GPIO_Init(SCL_PORT, __IIC_SCL_PIN, INPUT_SET);
#define __IIC_SCL_DIR_OUT() Simulate_IIC_GPIO_Init(SCL_PORT, __IIC_SCL_PIN, OUTPUT_SET);

#define __IIC_SDA_OnPull() 	 // 打开上拉
#define __IIC_SDA_OffPull()  // 关闭上拉

#define __IIC_DELAY()  delayus(1)

static void iic_start(void);
static void iic_stop(void);
static BOOL iic_write_byte(uint8_t u8value);
static uint8_t iic_read_byte(uint8_t ack);
void Simulate_IIC_GPIO_Init(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin,uint8_t mode)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */


  //HAL_GPIO_DeInit(GPIOx,GPIO_Pin);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_SET);


  GPIO_InitStruct.Pin = GPIO_Pin;
  if(mode==OUTPUT_SET)
  {
	  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
	  if(GPIO_Pin==__IIC_SCL_PIN)
	  {
		  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	  }
  }

  else if (mode==INPUT_SET)
	{
		GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	}

  /*Configure GPIO pin : MOTOR_ENABLE_Pin */


  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOx, &GPIO_InitStruct);

}
/*!
*  @brief         软件延时1us
*  @param        ulCount:延时时钟数
*  @return none
*
*/
void delayus(uint32_t us)
{
	  volatile unsigned int num;
	  volatile unsigned int t;


	  for (num = 0; num < us; num++)
	  {
	    t = 8;
	    while (t != 0)
	    {
	      t--;
	    }
	  }
}

void iic_init()
{
	extern SPI_HandleTypeDef hspi1;
	__HAL_RCC_GPIOA_CLK_ENABLE();
	HAL_SPI_DeInit(&hspi1);
	HAL_GPIO_DeInit(SCL_PORT,__IIC_SCL_PIN);
	HAL_GPIO_DeInit(SDA_PORT,__IIC_SDA_PIN);

	__IIC_SCL_DIR_OUT();
	__IIC_SCL_H();

	__IIC_SDA_DIR_OUT();
	__IIC_SDA_H();

}

void iic_disable()
{
	__IIC_SCL_H();
	__IIC_SDA_H();
}

static void iic_start()
{

	__IIC_SDA_H();
	__IIC_SCL_H();
	__IIC_DELAY();
	__IIC_SDA_L();
	__IIC_DELAY();
	__IIC_SCL_L();
}

static void iic_stop()
{
	__IIC_SDA_L();
	__IIC_SCL_L();
	__IIC_DELAY();
	__IIC_SCL_H();
	__IIC_SCL_H();
	__IIC_DELAY();
	__IIC_SDA_H();
	__IIC_SDA_H();
}
static BOOL iic_write_byte(uint8_t u8value)
{
	BOOL ack= 0;	//？？

	for(uint8_t i= 0; i< 8; i++)
	{
		__IIC_SCL_L();
		if(u8value& 0x80)
		{
			__IIC_SDA_H();
		}else
		{
			__IIC_SDA_L();
		}
		__IIC_DELAY();
		__IIC_SCL_H();
		__IIC_DELAY();
		u8value<<= 1;
	}

	//read ack

	__IIC_SCL_L();
	__IIC_SDA_H();//数据位拉高放弃控制，一定要开漏

	__IIC_SDA_DIR_IN();

	__IIC_DELAY();

	__IIC_SCL_H();
	//ack^= __IIC_SDA_IN();

	ack = (__IIC_SDA_READ() == GPIO_PIN_RESET ?1:0);



	__IIC_DELAY();

	__IIC_SCL_L();
	__IIC_SDA_DIR_OUT();


	return ack;
}

static uint8_t iic_read_byte(uint8_t ack)
{
	uint8_t u8value=0;

	__IIC_SDA_DIR_IN();

	for(uint8_t i= 0; i< 8; i++)
	{
		u8value<<= 1;
		__IIC_SCL_L();
		__IIC_DELAY();
		__IIC_SCL_H();
		if(__IIC_SDA_READ())
		{
			u8value += 1;
		}

		__IIC_DELAY();
	}
	__IIC_SCL_L();
	__IIC_SDA_DIR_OUT();

	if(ack== 1)
	{
		__IIC_SDA_L();
	}else
	{
		__IIC_SDA_H();
	}
	__IIC_DELAY();

	__IIC_SCL_H();

	__IIC_DELAY();
	__IIC_SCL_L();

	return u8value;
}





uint8_t I2C_WriteReg(uint8_t addr,uint8_t reg, uint8_t WriteData)
{
	BOOL f_ack;
	__IIC_SDA_DIR_OUT();
	iic_start();

	f_ack = iic_write_byte(addr);

	if (!f_ack)
	{

		iic_stop();
//		tfp_printf("IIC:1\r\n");
		return 0;
	}

	f_ack = iic_write_byte(reg);

	if (!f_ack)
	{
		iic_stop();
//		tfp_printf("IIC:2\r\n");
		return 0;
	}

	f_ack = iic_write_byte(WriteData);

	if (!f_ack)
	{
		iic_stop();
//		tfp_printf("IIC:3\r\n");
		return 0;
	}
	iic_stop();
	return 1;
}

uint8_t I2C_ReadReg(uint8_t addr,uint8_t reg,uint8_t *data)
{

	BOOL f_ack;

	iic_start();


	f_ack = iic_write_byte(addr);
	if(!f_ack)
    {
      iic_stop();
      //tfp_printf("IIC:4\r\n");
      return 0 ;
    }


	f_ack = iic_write_byte(reg);
	if(!f_ack)
    {
      iic_stop();
      //tfp_printf("IIC:5\r\n");
      return 0;
    }
	__IIC_DELAY();
	__IIC_SCL_H();
	iic_start();
	f_ack = iic_write_byte(addr|0x01);
	if(!f_ack)
    {
      iic_stop();
      //tfp_printf("IIC:6\r\n");
      return 0;
    }
	*data= iic_read_byte(0);
	iic_stop();
	return 1;
}
