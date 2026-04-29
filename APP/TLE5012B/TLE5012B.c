/*
 * TLE5012B.c
 *
 *  Created on: Aug 5, 2025
 *      Author: arisery
 */

#include "TLE5012B.h"
#include "stm32g4xx_hal.h"
#include "stm32g431xx.h"
#include "string.h"


#define TLE5012B_CS_GPIO_Port GPIOA
#define TLE5012B_CS_Pin GPIO_PIN_4



uint16_t _command[2];                      //!< \brief  command write data [0] = command [1] = data to write
uint16_t _received[MAX_REGISTER_MEM];      //!< \brief fetched data from sensor with last word = safety word
uint16_t _registers[CRC_NUM_REGISTERS + 2]; //!< \brief keeps track of the values stored in the 8 _registers, for which the CRC is calculated
uint16_t regMap[MAX_NUM_REG];              //!< Register map */
uint16_t safetyWord; //!< the last fetched safety word

BitField_t bitFields[] = { { REG_ACCESS_RU, REG_STAT, 0x1, 1, 0x00, 0 },       //!< 00 bits 0:0 SRST status watch dog
		{ REG_ACCESS_R, REG_STAT, 0x2, 1, 0x00, 0 },       //!< 01 bits 1:1 SWD status watch dog
		{ REG_ACCESS_R, REG_STAT, 0x4, 2, 0x00, 0 },       //!< 02 bits 2:2 SVR status voltage regulator
		{ REG_ACCESS_R, REG_STAT, 0x8, 3, 0x00, 0 },       //!< 03 bits 3:3 SFUSE status fuses
		{ REG_ACCESS_R, REG_STAT, 0x10, 4, 0x00, 0 },       //!< 04 bits 4:4 SDSPU status digital signal processing unit
		{ REG_ACCESS_RU, REG_STAT, 0x20, 5, 0x00, 0 },       //!< 05 bits 5:5 SOV status overflow
		{ REG_ACCESS_RU, REG_STAT, 0x40, 6, 0x00, 0 },       //!< 06 bits 6:6 SXYOL status X/Y data out limit
		{ REG_ACCESS_RU, REG_STAT, 0x80, 7, 0x00, 0 },       //!< 07 bits 7:7 SMAGOL status magnitude out limit
		{ REG_ACCESS_RES, REG_STAT, 0x100, 8, 0x00, 0 },       //!< 08 bits 8:8 reserved
		{ REG_ACCESS_R, REG_STAT, 0x200, 9, 0x00, 0 },       //!< 09 bits 9:9 SADCT status ADC test
		{ REG_ACCESS_R, REG_STAT, 0x400, 10, 0x00, 0 },       //!< 10 bits 10:10 SROM status ROM
		{ REG_ACCESS_RU, REG_STAT, 0x800, 11, 0x00, 0 },       //!< 11 bits 11:11 NOGMRXY no valid GMR XY Values
		{ REG_ACCESS_RU, REG_STAT, 0x1000, 12, 0x00, 0 },       //!< 12 bits 12:12 NOGMRA no valid GMR Angle Value
		{ REG_ACCESS_RW, REG_STAT, 0x6000, 13, 0x00, 0 },       //!< 13 bits 14:13 SNR slave number
		{ REG_ACCESS_RU, REG_STAT, 0x8000, 15, 0x00, 0 },       //!< 14 bits 15:15 RDST read status

		{ REG_ACCESS_RW, REG_ACSTAT, 0x1, 0, 0x00, 1 },       //!< 15 bits 0:0 ASRST Activation of Hardware Reset
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x2, 1, 0x00, 1 },       //!< 16 bits 1:1 ASWD Enable DSPU Watch dog
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x4, 2, 0x00, 1 },       //!< 17 bits 2:2 ASVR Enable Voltage regulator Check
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x8, 3, 0x00, 1 },       //!< 18 bits 3:3 ASFUSE Activation Fuse CRC
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x10, 4, 0x00, 1 },       //!< 19 bits 4:4 ASDSPU Activation DSPU BIST
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x20, 5, 0x00, 1 },       //!< 20 bits 5:5 ASOV Enable of DSPU Overflow Check
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x40, 6, 0x00, 1 },  //!< 21 bits 6:6 ASVECXY Activation of X,Y Out of Limit-Check
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x80, 7, 0x00, 1 },       //!< 22 bits 7:7 ASVEGMAG Activation of Magnitude Check
		{ REG_ACCESS_RES, REG_ACSTAT, 0x100, 8, 0x00, 1 },       //!< 23 bits 8:8 Reserved
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x200, 9, 0x00, 1 },       //!< 24 bits 9:9 ASADCT Enable ADC Test vector Check
		{ REG_ACCESS_RWU, REG_ACSTAT, 0x400, 10, 0x00, 1 },       //!< 25 bits 10:10 ASFRST Activation of Firmware Reset
		{ REG_ACCESS_RES, REG_ACSTAT, 0xF800, 11, 0x00, 1 },       //!< 26 bits 15:11 Reserved

		{ REG_ACCESS_RU, REG_AVAL, 0x7FFF, 0, 0x00, 2 }, //!< 27 bits 14:0 ANGVAL Calculated Angle Value (signed 15-bit)
		{ REG_ACCESS_R, REG_AVAL, 0x8000, 15, 0x00, 2 },       //!< 28 bits 15:15 RDAV Read Status, Angle Value

		{ REG_ACCESS_RU, REG_ASPD, 0x7FFF, 0, 0x00, 3 }, //!< 29 bits 14:0 ANGSPD Signed value, where the sign bit [14] indicates the direction of the rotation
		{ REG_ACCESS_R, REG_ASPD, 0x8000, 15, 0x00, 3 },       //!< 30 bits 15:15 RDAS Read Status, Angle Speed

		{ REG_ACCESS_RU, REG_AREV, 0xFF, 0, 0x00, 4 }, //!< 31 bits 8:0 REVOL Revolution counter. Increments for every full rotation in counter-clockwise direction
		{ REG_ACCESS_RWU, REG_AREV, 0x7E00, 9, 0x00, 4 }, //!< 32 bits 14:9 FCNT Internal frame counter. Increments every update period
		{ REG_ACCESS_R, REG_AREV, 0x8000, 15, 0x00, 4 },       //!< 33 its 15:15 RDREV Read Status, Revolution

		{ REG_ACCESS_RWU, REG_FSYNC, 0xFF, 0, 0x00, 5 }, //!< 34 bits 8:0 TEMPR Signed offset compensated temperature value
		{ REG_ACCESS_RU, REG_FSYNC, 0xFE00, 9, 0x00, 5 },    //!< 35 bits 15:9 FSYNC Frame Synchronization Counter Value

		{ REG_ACCESS_RW, REG_MOD_1, 0x3, 0, 0x00, 6 },       //!< 36 bits 1:0 IIFMOD Incremental Interface Mode
		{ REG_ACCESS_RW, REG_MOD_1, 0x4, 2, 0x00, 6 }, //!< 37 bits 2:2 DSPUHOLD if DSPU is on hold, no watch dog reset is performed by DSPU
		{ REG_ACCESS_RES, REG_MOD_1, 0x8, 3, 0x00, 6 },       //!< 38 bits 3:3 Reserved1
		{ REG_ACCESS_RW, REG_MOD_1, 0x10, 4, 0x00, 6 }, //!< 39 bits 4:4 CLKSEL switch to external clock at start-up only
		{ REG_ACCESS_RES, REG_MOD_1, 0x3FE0, 5, 0x00, 6 },       //!< 40 bits 13:5 Reserved2
		{ REG_ACCESS_RW, REG_MOD_1, 0x6000, 13, 0x00, 6 },       //!< 41 bits 15:14 FIRMD Update Rate Setting

		{ REG_ACCESS_RW, REG_SIL, 0x7, 0, 0x00, 7 },       //!< 42 bits 2:0 ADCTVX Test vector X
		{ REG_ACCESS_RW, REG_SIL, 0x38, 3, 0x00, 7 },       //!< 43 bits 5:3 ADCTVY Test vector Y
		{ REG_ACCESS_RW, REG_SIL, 0x40, 6, 0x00, 7 }, //!< 44 bits 6:6 ADCTVEN Sensor elements are internally disconnected and test voltages are connected to ADCs
		{ REG_ACCESS_RES, REG_SIL, 0x380, 7, 0x00, 7 },       //!< 45 bits 9:7 Reserved1
		{ REG_ACCESS_RW, REG_SIL, 0x400, 10, 0x00, 7 }, //!< 46 bits 10:10 FUSEREL Triggers reload of default values from laser fuses into configuration registers
		{ REG_ACCESS_RES, REG_SIL, 0x3800, 11, 0x00, 7 },       //!< 47 bits 13:11 Reserved2
		{ REG_ACCESS_RW, REG_SIL, 0x4000, 14, 0x00, 7 }, //!< 48 bits 14:14 FILTINV the X- and Y-signals are inverted. The angle output is then shifted by 180°
		{ REG_ACCESS_RW, REG_SIL, 0x8000, 15, 0x00, 7 }, //!< 49 bits 15:15 FILTPAR the raw X-signal is routed also to the raw Y-signal input of the filter so SIN and COS signal should be identical

		{ REG_ACCESS_RW, REG_MOD_2, 0x3, 0, 0x00, 8 }, //!< 50 bits 1:0 AUTOCAL Automatic calibration of offset and amplitude synchronicity for applications with full-turn
		{ REG_ACCESS_RW, REG_MOD_2, 0x4, 2, 0x00, 8 }, //!< 51 bits 2:2 PREDICT Prediction of angle value based on current angle speed
		{ REG_ACCESS_RW, REG_MOD_2, 0x8, 3, 0x00, 8 }, //!< 52 bits 3:3 ANGDIR Inverts angle and angle speed values and revolution counter behavior
		{ REG_ACCESS_RW, REG_MOD_2, 0x7FF0, 4, 0x00, 8 }, //!< 53 bits 14:4 ANGRANGE Changes the representation of the angle output by multiplying the output with a factor ANG_RANGE/128
		{ REG_ACCESS_RES, REG_MOD_2, 0x8000, 15, 0x00, 8 },       //!< 54 bits 15:15 Reserved1

		{ REG_ACCESS_RW, REG_MOD_3, 0x3, 0, 0x00, 9 },       //!< 55 bits 1:0 PADDRV Configuration of Pad-Driver
		{ REG_ACCESS_RW, REG_MOD_3, 0x4, 2, 0x00, 9 },       //!< 56 bits 2:2 SSCOD SSC-Interface Data Pin Output Mode
		{ REG_ACCESS_RW, REG_MOD_3, 0x8, 3, 0x00, 9 }, //!< 57 bits 3:3 SPIKEF Filters voltage spikes on input pads (IFC, SCK and CSQ)
		{ REG_ACCESS_RW, REG_MOD_3, 0xFFF0, 4, 0x00, 9 }, //!< 58 bits 15:4 ANG_BASE Sets the 0° angle position (12 bit value). Angle base is factory-calibrated to make the 0° direction parallel to the edge of the chip

		{ REG_ACCESS_RES, REG_OFFX, 0xF, 0, 0x00, 10 },       //!< 59 bits 3:0 Reserved1
		{ REG_ACCESS_RW, REG_OFFX, 0xFFF0, 4, 0x00, 10 }, //!< 60 bits 15:4 XOFFSET 12-bit signed integer value of raw X-signal offset correction at 25°C

		{ REG_ACCESS_RES, REG_OFFY, 0xF, 0, 0x00, 11 },       //!< 61 bits 3:0 Reserved1
		{ REG_ACCESS_RW, REG_OFFY, 0xFFF0, 4, 0x00, 11 }, //!< 62 bits 15:4 YOFFSET 12-bit signed integer value of raw Y-signal offset correction at 25°C

		{ REG_ACCESS_RES, REG_SYNCH, 0xF, 0, 0x00, 12 },       //!< 63 bits 3:0 Reserved1
		{ REG_ACCESS_RW, REG_SYNCH, 0xFFF0, 4, 0x00, 12 }, //!< 64 bits 15:4 SYNCH 12-bit signed integer value of amplitude synchronicity

		{ REG_ACCESS_RW, REG_IFAB, 0x3, 0, 0x00, 13 },       //!< 65 bits 1:0 IFADHYST Hysteresis (multi-purpose)
		{ REG_ACCESS_RW, REG_IFAB, 0x4, 2, 0x00, 13 },       //!< 66 bits 2:2 IFABOD IFA,IFB,IFC Output Mode
		{ REG_ACCESS_RW, REG_IFAB, 0x8, 3, 0x00, 13 },       //!< 67 bits 3:3 FIRUDR Initial filter update rate (FIR)
		{ REG_ACCESS_RW, REG_IFAB, 0xFFF0, 4, 0x00, 13 }, //!< 68 bits 15:4 ORTHO Orthogonality Correction of X and Y Components

		{ REG_ACCESS_RW, REG_MOD_4, 0x3, 0, 0x00, 14 },       //!< 69 bits 1:0 IFMD Interface Mode on IFA,IFB,IFC
		{ REG_ACCESS_RES, REG_MOD_4, 0x4, 2, 0x00, 14 },       //!< 70 bits 2:2 Reserved1
		{ REG_ACCESS_RW, REG_MOD_4, 0x18, 3, 0x00, 14 },       //!< 71 bits 4:3 IFABRES IIF resolution (multi-purpose)
		{ REG_ACCESS_RW, REG_MOD_4, 0x1E0, 5, 0x00, 14 },       //!< 72 bits 8:5 HSMPLP Hall Switch mode (multi-purpose)
		{ REG_ACCESS_RW, REG_MOD_4, 0x7E00, 9, 0x00, 14 }, //!< 73 bits 15:9 TCOXT 7-bit signed integer value of X-offset temperature coefficient

		{ REG_ACCESS_RW, REG_TCO_Y, 0x7F, 0, 0x00, 15 },       //!< 74 bits 7:0 CRCPAR CRC of Parameters
		{ REG_ACCESS_RW, REG_TCO_Y, 0x80, 8, 0x00, 15 },       //!< 75 bits 8:8 SBIST Startup-BIST
		{ REG_ACCESS_RW, REG_TCO_Y, 0x7E00, 9, 0x00, 15 }, //!< 76 bits 15:9 TCOYT 7-bit signed integer value of Y-offset temperature coefficient

		{ REG_ACCESS_R, REG_ADC_X, 0xFFFF, 0, 0x00, 16 },       //!< 77 bits 15:0 ADCX ADC value of X-GMR

		{ REG_ACCESS_R, REG_ADC_Y, 0xFFFF, 0, 0x00, 17 },       //!< 78 bits 15:0 ADCY ADC value of Y-GMR

		{ REG_ACCESS_RU, REG_D_MAG, 0x3FF, 0, 0x00, 18 }, //!< 79 bits 9:0 MAG Unsigned Angle Vector Magnitude after X, Y error compensation (due to temperature)
		{ REG_ACCESS_RES, REG_D_MAG, 0xFC00, 10, 0x00, 18 },       //!< 80 bits 15:10 Reserved1

		{ REG_ACCESS_RU, REG_T_RAW, 0x3FF, 0, 0x00, 19 }, //!< 81 bits 9:0 TRAW Temperature Sensor Raw-Value at ADC without offset
		{ REG_ACCESS_RES, REG_T_RAW, 0xFC00, 10, 0x00, 19 },       //!< 82 bits 14:10 Reserved1
		{ REG_ACCESS_RU, REG_T_RAW, 0x8000, 15, 0x00, 19 }, //!< 83 bits 15:15 TTGL Temperature Sensor Raw-Value Toggle toggles after every new temperature value

		{ REG_ACCESS_RU, REG_IIF_CNT, 0x7FFF, 0, 0x00, 20 }, //!< 84 bits 14:0 IIFCNT 14 bit counter value of IIF increments
		{ REG_ACCESS_RES, REG_IIF_CNT, 0x8000, 15, 0x00, 20 },       //!< 85 bits 15:14 Reserved1

		{ REG_ACCESS_R, REG_T25O, 0x1FFF, 0, 0x00, 21 }, //!< 86 bit 8:0 T250 Signed offset value at 25°C temperature; 1dig=0.36°C
		{ REG_ACCESS_RES, REG_T25O, 0xFE00, 9, 0x00, 21 },       //!< 87 bits 15:9 Reserved1
		};
AddressField_t addrFields[] = { { REG_STAT, 1 },    //!< \brief STAT status register
		{ REG_ACSTAT, 2 },    //!< \brief ACSTAT activation status register
		{ REG_AVAL, 3 },    //!< \brief AVAL angle value register
		{ REG_ASPD, 4 },    //!< \brief ASPD angle speed register
		{ REG_AREV, 5 },    //!< \brief AREV angle revolution register
		{ REG_FSYNC, 6 },    //!< \brief FSYNC frame synchronization register
		{ REG_MOD_1, 7 },    //!< \brief MOD_1 interface mode1 register
		{ REG_SIL, 8 },    //!< \brief SIL register
		{ REG_MOD_2, 9 },    //!< \brief MOD_2 interface mode2 register
		{ REG_MOD_3, 10 },    //!< \brief MOD_3 interface mode3 register
		{ REG_OFFX, 11 },    //!< \brief OFFX offset x
		{ REG_OFFY, 12 },    //!< \brief OFFY offset y
		{ REG_SYNCH, 13 },    //!< \brief SYNCH synchronicity
		{ REG_IFAB, 14 },    //!< \brief IFAB register
		{ REG_MOD_4, 15 },    //!< \brief MOD_4 interface mode4 register
		{ REG_TCO_Y, 16 },    //!< \brief TCO_Y temperature coefficient register
		{ REG_ADC_X, 17 },    //!< \brief ADC_X ADC X-raw value
		{ REG_ADC_Y, 18 },    //!< \brief ADC_Y ADC Y-raw value
		{ REG_D_MAG, 19 },    //!< \brief D_MAG angle vector magnitude
		{ REG_T_RAW, 20 },    //!< \brief T_RAW temperature sensor raw-value
		{ REG_IIF_CNT, 21 },    //!< \brief IIF_CNT IIF counter value
		{ REG_T25O, 22 },    //!< \brief T25O temperature 25°c offset value
		};

safetyWord_t safetyword;



/*
* @brief Initialize the TLE5012B sensor
*/
void TLE5012B_Init()
{
extern SPI_HandleTypeDef hspi1;
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_1LINE;
  hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

  hspi1.MspInitCallback=TLE5012B_GPIO_Init;
  hspi1.MspDeInitCallback=TLE5012B_DeInit;

  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Encoder_Error_Handler();
  }



}
void TLE5012B_GPIO_Init()
{
	 GPIO_InitTypeDef GPIO_InitStruct = {0};
 
  /* USER CODE BEGIN SPI1_MspInit 0 */

  /* USER CODE END SPI1_MspInit 0 */
    /* SPI1 clock enable */
    __HAL_RCC_SPI1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**SPI1 GPIO Configuration
    PA5     ------> SPI1_SCK
    PA7     ------> SPI1_MOSI
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN SPI1_MspInit 1 */

  /* USER CODE END SPI1_MspInit 1 */
  
}
void TLE5012B_DeInit()
{
	    /* Peripheral clock disable */
    __HAL_RCC_SPI1_CLK_DISABLE();

    /**SPI1 GPIO Configuration
    PA5     ------> SPI1_SCK
    PA6     ------> SPI1_MISO
    PA7     ------> SPI1_MOSI
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5|GPIO_PIN_7);
	/******SPI1_CS Pin 
	PA4	     ------>SPI1  CS			
	*/
	HAL_GPIO_DeInit(TLE5012B_CS_GPIO_Port,TLE5012B_CS_Pin);
}
/*
 * @private declaration
 */
void setCSPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
/*!
 * \brief Returns the safety word slave number to identify the sensor
 * @return slaveNum setting in safety word
 */
enum slaveNum responseSlave()
{
	return (safetyword.RESP == 0x7 ?
			TLE5012B_S3 : (safetyword.RESP == 0xB ? TLE5012B_S2 : (safetyword.RESP == 0xD ? TLE5012B_S1 : TLE5012B_S0)));
}

/*!
 * \brief Function separates safety word bits
 * @param [in,out] reg actual safety or last fetched as default
 * @return safety word
 */
uint16_t fetch_Safety(uint16_t reg)
{
	safetyword.CRC_8 = (reg & 0x7F);
	safetyword.RESP = (reg & 0xF00) >> 8;
	safetyword.STAT_ANG = (reg & 0x1000) >> 12;
	safetyword.STAT_ACC = (reg & 0x2000) >> 13;
	safetyword.STAT_ERR = (reg & 0x4000) >> 14;
	safetyword.STAT_RES = (reg & 0x8000) >> 15;
	return (reg);
}
/**
 * @brief       Gets the bit field value
 *
 * @param[in]   bitField    Bit field parameters structure
 * @param[out]  bitFValue   Value of the bit field
 * @retval      TRUE if success
 * @retval      FALSE if register access denied
 * @pre         None
 */
uint8_t getBitField(BitField_t bitField, uint16_t *bitFValue)
{
	bool err = false;
	if ((REG_ACCESS_R & bitField.regAccess) == REG_ACCESS_R)
	{
		//Tle5012b *p = static_cast<Tle5012b*>(parent_);
		if ((REG_ACCESS_U & bitField.regAccess) == REG_ACCESS_U)
		{
			triggerUpdate();
		}
		readFromSensor(addrFields[bitField.posMap].regAddress, &regMap[bitField.posMap], UPD_low, SAFE_high);
		*bitFValue = ((regMap[bitField.posMap] & bitField.mask) >> bitField.position);
		err = true;
	}

	return err;
}
// begin generic data transfer functions
uint8_t readFromSensor(uint16_t command, uint16_t *data, enum updTypes upd, enum safetyTypes safe)
{
	uint8_t checkError = NO_ERROR;

	_command[0] = READ_SENSOR | command | upd | safe;
	memset(_received, 0, MAX_REGISTER_MEM * 2);
	sendReceive(_command, 1, _received, 2);
	*data = _received[0];
	if (safe == SAFE_high)
	{
		checkError = checkSafety(_received[1], _command[0], &_received[0], 1);
		if (checkError != NO_ERROR)
		{
			*data = 0;
		}
	}
	return checkError;
}
uint8_t sendReceive(uint16_t *sent_data, uint16_t size_of_sent_data, uint16_t *received_data,
		uint16_t size_of_received_data)
{
	extern SPI_HandleTypeDef hspi1;
	//setCSPin(csPort, csPin);
	//sendReceiveSpi(sent_data,size_of_sent_data,received_data,size_of_received_data);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
	//HAL_SPI_TransmitReceive(&hspi1, sent_data, size_of_sent_data, Size, Timeout)
	HAL_SPI_Transmit(&hspi1,(uint8_t*) sent_data, size_of_sent_data, 1);
	HAL_SPI_Receive(&hspi1, (uint8_t*)received_data, size_of_received_data, 1);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
	return true;
}
void triggerUpdate()
{
	uint8_t t = 12;
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

	while (t != 0)
	{
		t--;
	}
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

}
void setCSPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
	HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_RESET);
}
uint8_t readMoreRegisters(uint16_t command, uint16_t *data, enum updTypes upd, enum safetyTypes safe)
{
	enum errorTypes checkError = NO_ERROR;

	_command[0] = READ_SENSOR | command | upd | safe;
	uint16_t _received[MAX_REGISTER_MEM] = { 0 };
	uint16_t _recDataLength = (_command[0] & (0x000F)); // Number of registers to read
	sendReceive(_command, 1, _received, _recDataLength + safe);
	memcpy(data, _received, (_recDataLength) * sizeof(uint16_t));
	if (safe == SAFE_high)
	{
		checkError = checkSafety(_received[_recDataLength], _command[0], _received, _recDataLength);
		if (checkError != NO_ERROR)
		{
			data = 0;
		}
	}
	return (checkError);
}

uint8_t writeToSensor(uint16_t command, uint16_t dataToWrite, bool changeCRC)
{
	uint16_t safety = 0;
	_command[0] = WRITE_SENSOR | command | SAFE_high;
	_command[1] = dataToWrite;
	sendReceive(_command, 2, &safety, 1);

	enum errorTypes checkError = checkSafety(safety, _command[0], &_command[1], 1);
	//if we write to a register, which changes the CRC.
	if (changeCRC)
	{
		checkError = regularCrcUpdate();
	}
	return (checkError);
}

uint8_t writeTempCoeffUpdate(uint16_t dataToWrite)
{
	uint16_t safety = 0;
	uint16_t readreg = 0;
	triggerUpdate();
	_command[0] = WRITE_SENSOR | REG_TCO_Y | SAFE_high;
	_command[1] = dataToWrite;
	sendReceive(_command, 2, &safety, 1);
	enum errorTypes checkError = checkSafety(safety, _command[0], &_command[1], 1);
	//
	checkError = readStatus(&readreg, UPD_low, SAFE_high);
	if (readreg & 0x0008)
	{
		checkError = regularCrcUpdate();
	}
	return (checkError);
}
// end generic data transfer functions

//-----------------------------------------------------------------------------
// begin CRC functions
uint8_t checkSafety(uint16_t safety, uint16_t command, uint16_t *readreg, uint16_t length)
{
	enum errorTypes errorCheck;
	safetyWord = safety;

	if (!((safety) & SYSTEM_ERROR_MASK))
	{
		errorCheck = SYSTEM_ERROR;
		resetSafety();
	}
	else if (!((safety) & INTERFACE_ERROR_MASK))
	{
		errorCheck = INTERFACE_ACCESS_ERROR;
		//resetSafety();
	}
	else if (!((safety) & INV_ANGLE_ERROR_MASK))
	{
		errorCheck = INVALID_ANGLE_ERROR;
		//resetSafety();
	}
	else
	{
		//resetSafety();
		uint16_t lengthOfTemp = length * 2 + 2;
		uint8_t temp[lengthOfTemp];

		temp[0] = getFirstByte(command);
		temp[1] = getSecondByte(command);

		for (uint16_t i = 0; i < length; i++)
		{
			temp[2 + 2 * i] = getFirstByte(readreg[i]);
			temp[2 + 2 * i + 1] = getSecondByte(readreg[i]);
		}

		uint8_t crcReceivedFinal = getSecondByte(safety);
		uint8_t crc = crcCalc(temp, lengthOfTemp);

		if (crc == crcReceivedFinal)
		{
			errorCheck = NO_ERROR;
		}
		else
		{
			errorCheck = CRC_ERROR;
			resetSafety();
		}
	}
	return (errorCheck);
}

void resetSafety()
{
	uint16_t command = READ_SENSOR + SAFE_high;
	uint16_t receive[4];
	triggerUpdate();
	sendReceive(&command, 1, receive, 3);
}

uint8_t resetFirmware()
{
	uint16_t rawData = 0x401;
	enum errorTypes status = writeActivationStatus(rawData);
	return (status);
}

uint8_t regularCrcUpdate()
{
	readBlockCRC();
	uint8_t temp[16];
	for (uint8_t i = 0; i < CRC_NUM_REGISTERS; i++)
	{
		temp[2 * i] = getFirstByte(_registers[i]);
		temp[(2 * i) + 1] = getSecondByte(_registers[i]);
	}
	uint8_t crc = crcCalc(temp, 15);
	uint16_t firstTempByte = (uint16_t) temp[14];
	uint16_t secondTempByte = (uint16_t) crc;
	uint16_t valToSend = (firstTempByte << 8) | secondTempByte;
	_registers[7] = valToSend;

	return (writeTempCoeffUpdate(valToSend));
}
/*!
 * Gets the first byte of a 2 byte word
 * @param twoByteWord insert word of two bytes long
 * @return returns the first byte
 */
uint8_t getFirstByte(uint16_t twoByteWord)
{
	return ((uint8_t) (twoByteWord >> 8));
}

/*!
 * Gets the second byte of the 2 byte word
 * @param twoByteWord insert word of two bytes long
 * @return returns the second byte
 */
uint8_t getSecondByte(uint16_t twoByteWord)
{
	return ((uint8_t) twoByteWord);
}

/*!
 * Function for calculation the CRC.
 * @param data byte long data for CRC check
 * @param length length of data
 * @return returns 8bit CRC
 */
uint8_t crc8(uint8_t *data, uint8_t length)
{
	uint32_t crc=0;
	int16_t i, bit;

	crc = CRC_SEED;
	for (i = 0; i < length; i++)
	{
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
		{
			if ((crc & 0x80) != 0)
			{
				crc <<= 1;
				crc ^= CRC_POLYNOMIAL;
			}
			else
			{
				crc <<= 1;
			}
		}
	}

	return ((~crc) & CRC_SEED);
}

/*!
 * Function for calculation of the CRC
 * @param crcData byte long data for CRC check
 * @param length length of data
 * @return runs crc8 calculation and returns CRC
 */
uint8_t crcCalc(uint8_t *crcData, uint8_t length)
{
	return (crc8(crcData, length));
}

/*!
 * Calculate the angle speed
 * @param angRange set angular range value
 * @param rawAngleSpeed raw speed value from read function
 * @param firMD
 * @param predictionVal
 * @return calculated angular speed
 */
double calculateAngleSpeed(double angRange, int16_t rawAngleSpeed, uint16_t firMD, uint16_t predictionVal)
{
	double finalAngleSpeed;
	double microsecToSec = 0.000001;
	double firMDVal;
	if (firMD == 1)
	{
		firMDVal = 42.7;
	}
	else if (firMD == 0)
	{
		firMDVal = 21.3;
	}
	else if (firMD == 2)
	{
		firMDVal = 85.3;
	}
	else if (firMD == 3)
	{
		firMDVal = 170.6;
	}
	else
	{
		firMDVal = 0;
	}
	finalAngleSpeed = ((angRange / POW_2_15) * ((double) rawAngleSpeed))
			/ (((double) predictionVal) * firMDVal * microsecToSec);
	return (finalAngleSpeed);
}
// end CRC functions

//-----------------------------------------------------------------------------
// begin read functions
uint8_t readBlockCRC()
{
	_command[0] = READ_BLOCK_CRC;
	_registers[CRC_NUM_REGISTERS + 1] = 0;  // Number of CRC Registers + 1 Register for Safety word
	sendReceive(_command, 1, _registers, CRC_NUM_REGISTERS + 1);
	enum errorTypes checkError = checkSafety(_registers[8], READ_BLOCK_CRC, _registers, CRC_NUM_REGISTERS);
	resetSafety();
	return (checkError);
}

uint8_t readStatus(uint16_t *data, enum updTypes upd, enum safetyTypes safe)
{
	return (readFromSensor(REG_STAT, data, upd, safe));
}

uint8_t readActivationStatus(uint16_t *data, enum updTypes upd, enum safetyTypes safe)
{
	// 从传感器读取数据
	return (readFromSensor(REG_ACSTAT, data, upd, safe));
}
uint8_t readSIL(uint16_t *data)
{
	return (readFromSensor(REG_SIL, data, UPD_low, SAFE_high));
}
uint8_t readIntMode1(uint16_t *data)
{
	return (readFromSensor(REG_MOD_1, data, UPD_low, SAFE_high));
}
uint8_t readIntMode2(uint16_t *data)
{
	return (readFromSensor(REG_MOD_2, data, UPD_low, SAFE_high));
}
uint8_t readIntMode3(uint16_t *data)
{
	return (readFromSensor(REG_MOD_3, data, UPD_low, SAFE_high));
}
uint8_t readIntMode4(uint16_t *data)
{
	return (readFromSensor(REG_MOD_4, data, UPD_low, SAFE_high));
}
uint8_t readOffsetX(uint16_t *data)
{
	return (readFromSensor(REG_OFFX, data, UPD_low, SAFE_high));
}
uint8_t readOffsetY(uint16_t *data)
{
	return (readFromSensor(REG_OFFY, data, UPD_low, SAFE_high));
}
uint8_t readSynch(uint16_t *data)
{
	return (readFromSensor(REG_SYNCH, data, UPD_low, SAFE_high));
}
uint8_t readIFAB(uint16_t *data)
{
	return (readFromSensor(REG_IFAB, data, UPD_low, SAFE_high));
}
uint8_t readTempCoeff(uint16_t *data)
{
	return (readFromSensor(REG_TCO_Y, data, UPD_low, SAFE_high));
}
uint8_t readTempDMag(uint16_t *data)
{
	return (readFromSensor(REG_D_MAG, data, UPD_low, SAFE_high));
}
uint8_t readTempIIFCnt(uint16_t *data)
{
	return (readFromSensor(REG_IIF_CNT, data, UPD_low, SAFE_high));
}
uint8_t readTempRaw(uint16_t *data)
{
	return (readFromSensor(REG_T_RAW, data, UPD_low, SAFE_high));
}
uint8_t readTempT25(uint16_t *data)
{
	return (readFromSensor(REG_T25O, data, UPD_low, SAFE_high));
}
uint8_t readRawX(int16_t *data)
{
	uint16_t rawData = 0;
	enum errorTypes status = readFromSensor(REG_ADC_X, &rawData, UPD_low, SAFE_high);
	if (status != NO_ERROR)
	{
		return (status);
	}
	*data = rawData;
	return (status);
}
uint8_t readRawY(int16_t *data)
{
	uint16_t rawData = 0;
	enum errorTypes status = readFromSensor(REG_ADC_Y, &rawData, UPD_low, SAFE_high);
	if (status != NO_ERROR)
	{
		return (status);
	}
	*data = rawData;
	return (status);
}
// end read functions
//-----------------------------------------------------------------------------
// begin get functions
uint8_t getAngleValue(double *angleValue)
{
	uint16_t rawData = 0;
	enum errorTypes status = readFromSensor(REG_AVAL, &rawData, UPD_low, SAFE_high);
	if (status != NO_ERROR)
	{
		return (status);
	}
	rawData = (rawData & (DELETE_BIT_15));
	//check if the value received is positive or negative
	if (rawData & CHECK_BIT_14)
	{
		rawData = rawData - CHANGE_UINT_TO_INT_15;
	}

	*angleValue = (ANGLE_360_VAL / POW_2_15) * ((double) rawData);
	return (status);
}
uint16_t getRawAngleValue(void)
{
	uint16_t bitf = 0x00;
	getBitField(bitFields[REG_AVAL_ANGVAL], &bitf);
	return bitf;
}
uint8_t getTemperature(double *temperature)
{
	uint16_t rawData = 0;
	enum errorTypes status = readFromSensor(REG_FSYNC, &rawData, UPD_low, SAFE_high);
	if (status != NO_ERROR)
	{
		return (status);
	}
	rawData = (rawData & (DELETE_7BITS));
	//check if the value received is positive or negative
	if (rawData & CHECK_BIT_9)
	{
		rawData = rawData - CHANGE_UNIT_TO_INT_9;
	}

	*temperature = (rawData + TEMP_OFFSET) / (TEMP_DIV);
	return (status);
}
uint8_t getNumRevolutions(int16_t *numRev, enum updTypes upd, enum safetyTypes safe)
{
	uint16_t rawData = 0;
	enum errorTypes status = readFromSensor(REG_AREV, &rawData, upd, safe);
	if (status != NO_ERROR)
	{
		return (status);
	}
	rawData = (rawData & (DELETE_7BITS));
	//check if the value received is positive or negative
	if (rawData & CHECK_BIT_9)
	{
		rawData = rawData - CHANGE_UNIT_TO_INT_9;
	}
	*numRev = rawData;
	return (status);
}

uint8_t getAngleSpeed(double *finalAngleSpeed, int16_t *rawSpeed)
{
	int8_t numOfData = 0x6;
	uint16_t rawData[numOfData];

	enum errorTypes status = readMoreRegisters(REG_ASPD + numOfData, rawData, UPD_low, SAFE_high);
	if (status != NO_ERROR)
	{
		return (status);
	}

	// Prepare raw speed
	*rawSpeed = rawData[0];
	*rawSpeed = (*rawSpeed & (DELETE_BIT_15));
	// check if the value received is positive or negative
	if (*rawSpeed & CHECK_BIT_14)
	{
		*rawSpeed = *rawSpeed - CHANGE_UINT_TO_INT_15;
	}

	// Prepare firMDVal
	uint16_t firMDVal = rawData[3];
	firMDVal >>= 14;

	// Prepare intMode2Prediction
	uint16_t intMode2Prediction = rawData[5];
	if (intMode2Prediction & 0x0004)
	{
		intMode2Prediction = 3;
	}
	else
	{
		intMode2Prediction = 2;
	}

	// Prepare angle range
	uint16_t rawAngleRange = rawData[5];
	rawAngleRange &= GET_BIT_14_4;
	rawAngleRange >>= 4;
	double angleRange = ANGLE_360_VAL * (POW_2_7 / (double) (rawAngleRange));

	//checks the value of fir_MD according to which the value in the calculation of the speed will be determined
	//according to if prediction is enabled then, the formula for speed changes
	*finalAngleSpeed = calculateAngleSpeed(angleRange, *rawSpeed, firMDVal, intMode2Prediction);
	return (status);
}
uint8_t getAngleRange(double *angleRange)
{
	uint16_t rawData = 0;
	uint8_t status = readIntMode2(&rawData);
	if (status != NO_ERROR)
	{
		return (status);
	}
	//Angle Range is stored in bytes 14 - 4, so you have to do this bit shifting to get the right value
	rawData &= GET_BIT_14_4;
	rawData >>= 4;
	*angleRange = ANGLE_360_VAL * (POW_2_7 / (double) (rawData));
	return (status);
}

// end get functions

//-----------------------------------------------------------------------------
// begin write functions
uint8_t writeIntMode2(uint16_t dataToWrite)
{
	return (writeToSensor(REG_MOD_2, dataToWrite, true));
}
uint8_t writeIntMode3(uint16_t dataToWrite)
{
	return (writeToSensor(REG_MOD_3, dataToWrite, true));
}
uint8_t writeOffsetX(uint16_t dataToWrite)
{
	return (writeToSensor(REG_OFFX, dataToWrite, true));
}
uint8_t writeOffsetY(uint16_t dataToWrite)
{
	return (writeToSensor(REG_OFFY, dataToWrite, true));
}
uint8_t writeSynch(uint16_t dataToWrite)
{
	return (writeToSensor(REG_SYNCH, dataToWrite, true));
}
uint8_t writeIFAB(uint16_t dataToWrite)
{
	return (writeToSensor(REG_IFAB, dataToWrite, true));
}
uint8_t writeIntMode4(uint16_t dataToWrite)
{
	return (writeToSensor(REG_MOD_4, dataToWrite, true));
}
uint8_t writeTempCoeff(uint16_t dataToWrite)
{
	return (writeToSensor(REG_TCO_Y, dataToWrite, true));
}
uint8_t writeActivationStatus(uint16_t dataToWrite)
{
	return (writeToSensor(REG_ACSTAT, dataToWrite, false));
}
uint8_t writeIntMode1(uint16_t dataToWrite)
{
	return (writeToSensor(REG_MOD_1, dataToWrite, false));
}
uint8_t writeSIL(uint16_t dataToWrite)
{
	return (writeToSensor(REG_SIL, dataToWrite, false));
}
uint8_t writeSlaveNumber(uint16_t dataToWrite)
{
	return (writeToSensor(WRITE_SENSOR, dataToWrite, false));
}
// end write functions

uint8_t readRegMap()
{
	enum errorTypes status;

	triggerUpdate();
	for (int8_t i = 0; i < MAX_NUM_REG; i++)
	{
		status = readFromSensor(addrFields[i].regAddress, &regMap[i], UPD_low, SAFE_high);
	}

	return (status);
}

uint8_t writeInterfaceType(enum interfaceType_t iface)
{
	uint16_t rawData = 0;

	enum errorTypes status = readIntMode4(&rawData);
	if (status != NO_ERROR)
	{
		return (status);
	}

	rawData &= ~(1UL << 0);
	rawData &= ~(1UL << 1);
	rawData = rawData | iface;
	status = writeIntMode4(rawData);

	return (status);
}

uint8_t setCalibration(enum calibrationMode_t calMode)
{
	uint16_t rawData = 0;

	enum errorTypes status = readIntMode2(&rawData);
	if (status != NO_ERROR)
	{
		return (status);
	}

	rawData &= ~(1UL << 0);
	rawData &= ~(1UL << 1);
	rawData = rawData | calMode;
	status = writeIntMode2(rawData);

	return (status);
}
// end register functions

