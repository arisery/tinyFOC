/*
 * TLE5012B.h
 *
 *  Created on: Aug 5, 2025
 *      Author: arisery
 */

#ifndef TLE5012B_TLE5012B_H_
#define TLE5012B_TLE5012B_H_

#include "stdbool.h"

#include "stdint.h"
#include "encoder.h"
/*@user setting
 *
 *
 */
#define csPin GPIO_PIN_4
#define csPort GPIOA

/**
 * @addtogroup tle5012util
 *
 * @{
 */

// Common macros
#define TRIGGER_DELAY               5         //!< \brief 5 microseconds trigger delay time

// Sensor registers
#define READ_SENSOR                 0x8000    //!< \brief base command for read
#define WRITE_SENSOR                0x5000    //!< \brief base command for write
#define READ_BLOCK_CRC              0x8088    //!< \brief initialize block CRC check command

// Bitmasks for several read and write functions
#define SYSTEM_ERROR_MASK           0x4000    //!< \brief System error masks for safety words
#define INTERFACE_ERROR_MASK        0x2000    //!< \brief Interface error masks for safety words
#define INV_ANGLE_ERROR_MASK        0x1000    //!< \brief Angle error masks for safety words

#define CRC_POLYNOMIAL              0x1D      //!< \brief values used for calculating the CRC
#define CRC_SEED                    0xFF
#define CRC_NUM_REGISTERS           0x0008    //!< \brief number of CRC relevant registers
#define MAX_REGISTER_MEM            0x0030    //!< \brief max readable register values buffer
#define MAX_NUM_REG                 0x16      //!< \brief defines the value for temporary data to read all readable registers

#define DELETE_BIT_15               0x7FFF    //!< \brief Value used to delete everything except the first 15 bits
#define CHANGE_UINT_TO_INT_15       0x8000    //!< \brief Value used to change unsigned 16bit integer into signed
#define CHECK_BIT_14                0x4000    //!< \brief
#define GET_BIT_14_4                0x7FF0    //!< \brief

#define DELETE_7BITS                0x01FF    //!< \brief values used to calculate 9 bit signed integer sent by the sensor
#define CHANGE_UNIT_TO_INT_9        0x0200    //!< \brief Value used to change unsigned 9bit integer into signed
#define CHECK_BIT_9                 0x0100

#define POW_2_15                    32768.0   //!< \brief values used to for final calculations of angle speed, revolutions, range and value
#define POW_2_7                     128.0     //!< \brief
#define ANGLE_360_VAL               360.0f     //!< \brief

#define TEMP_OFFSET                 152.0     //!< \brief values used to calculate the temperature
#define TEMP_DIV                    2.776


enum slaveNum
	{
		TLE5012B_S0 = 0x0000, //!< \brief TLE5012B_S0 default setting for only one sensor on the SPI
		TLE5012B_S1 = 0x2000, //!< \brief TLE5012B_S1 second sensor needs also a second CSQ
		TLE5012B_S2 = 0x4000, //!< \brief TLE5012B_S2 third sensor and ditto
		TLE5012B_S3 = 0x6000  //!< \brief TLE5012B_S3 fourth sensor and ditto
	};

typedef struct safetyWord
{  //!< \brief Safety word bit setting
	bool STAT_RES;           //!< \brief bits 15:15 Indication of chip reset or watchdog overflow
	bool STAT_ERR;           //!< \brief bits 14:14 System error
	bool STAT_ACC;           //!< \brief bits 13:13 Interface access error
	bool STAT_ANG;           //!< \brief bits 12:12 Invalid angle value
	uint8_t RESP;            //!< \brief bits 11:8 Sensor number response indicator
	uint8_t CRC_8;             //!< \brief bits 7:0 Status ADC Test

} safetyWord_t;
/**
 * @brief Error types from safety word
 */
enum errorTypes
{
	NO_ERROR = 0x00,  //!< \brief NO_ERROR = Safety word was OK
	SYSTEM_ERROR = 0x01,  //!< \brief SYSTEM_ERROR = over/under voltage, VDD negative, GND off, ROM defect
	INTERFACE_ACCESS_ERROR = 0x02,  //!< \brief INTERFACE_ACCESS_ERROR = wrong address or wrong lock
	INVALID_ANGLE_ERROR = 0x03,  //!< \brief INVALID_ANGLE_ERROR = NO_GMR_A = 1 or NO_GMR_XY = 1
	ANGLE_SPEED_ERROR = 0x04,  //!< \brief ANGLE_SPEED_ERROR = combined error, angular speed calculation wrong
	CRC_ERROR = 0xFF  //!< \brief CRC_ERROR = Cyclic Redundancy Check (CRC), which includes the STAT and RESP bits wrong
};

//!< \brief Set the UPDate bit high (read from update buffer) or low (read directly)
enum updTypes
{
	UPD_low = 0x0000,              //!< \brief read normal registers
	UPD_high = 0x0400,              //!< \brief read update buffer registers
};

//!< \brief Switch on/off safety word generation
enum safetyTypes
{
	SAFE_low = 0x0000,             //!< \brief switch of safety word generation
	SAFE_high = 0x0001,             //!< \brief switch on safety word generation
};

/*!
 * \brief Automatic calibration of offset and amplitude synchronicity for applications
 * with full-turn. Only 1 LSB corrected at each update. CRC check of calibration
 * registers is automatically disabled if AUTOCAL activated.
 */
enum calibrationMode_t
{
	noAutoCal = 0x0,             //!< noAutoCal = no auto-calibration
	mode1,          //!< mode1 update every angle update cycle (FIR_MD setting)
	mode2,          //!< mode2 update every 1.5 revolutions
	mode3           //!< mode3 update every 11.25°
};

enum angleRange_t
{
	factor1 = 0x080, //!< magnetic angle from -180° to +180°, mapped values from -16384 to 16384
	factor4 = 0x200, //!< magnetic angle from -45° to +45°, mapped values from -16384 to 16384
	factor5 = 0x040  //!< magnetic angle from -180° to +180°, mapped values from -8192 to 8192
};

/*!
 * \brief List of possible interface types witch are preset by fuses and can
 * be changed into each other
 */
enum interfaceType_t
{
	IIF = 0,  //!< IIF Incremental Interface (IIF)
	PWM,      //!< PWM Pulse-Width-Modulation (PWM)
	HSM,      //!< HSM Hall Switch Mode (HSM)
	SPC,      //!< SPC Short-PWM-Code (SPC)
	SSC       //!< SSC Synchronous Serial Communication (SSC)
};

//!< \brief List of possible Sensor types and PCB variants with and without attached XMC2Go
enum sensorType_t
{
	TLE5012B_E1000 = 0x0,  //!< TLE5012B_E1000 Sensor2Go variant
	TLE5012B_E3005,       //!< TLE5012B_E3005
	TLE5012B_E5000,       //!< TLE5012B_E5000 Sensor2Go variant
	TLE5012B_E5020,       //!< TLE5012B_E5020
	TLE5012B_E9000,       //!< TLE5012B_E9000 Sensor2Go variant
};

/**
 * \brief Register access type
 */
enum Access_t
{
	REG_ACCESS_R = (0x01U),      //!< \brief Read access register */
	REG_ACCESS_W = (0x02U),      //!< \brief Write access register */
	REG_ACCESS_RW = (0x03U),      //!< \brief Read & write access register */
	REG_ACCESS_U = (0x04U),      //!< \brief Update register */
	REG_ACCESS_RU = (0x05U),      //!< \brief Read & update register */
	REG_ACCESS_RWU = (0x07U),      //!< \brief Read & write & update register */
	REG_ACCESS_RES = (0x10U)       //!< \brief Reserved access register */
};

/**
 * \brief Bit field parameters
 */
typedef struct
{
	uint8_t regAccess;              //!< \brief Bitfield register access */
	uint16_t regAddress;             //!< \brief Bitfiled register address */
	uint16_t mask;                   //!< \brief Bitfield mask */
	uint8_t position;               //!< \brief Bitfiled position */
	uint8_t resetValue;             //!< \brief Bitfield register reset value */
	uint8_t posMap;                 //!< \brief Bitfield position of register in regMap */
} BitField_t;

/**
 * @brief Register address field
 *
 */
typedef struct
{
	uint16_t regAddress;            //!< \brief Addressfield register address */
	uint8_t posMap;                //!< \brief Addressfield register regMap position */
} AddressField_t;

enum Addr_t
{
	REG_STAT = (0x0000U),    //!< \brief STAT status register
	REG_ACSTAT = (0x0010U),    //!< \brief ACSTAT activation status register
	REG_AVAL = (0x0020U),    //!< \brief AVAL angle value register
	REG_ASPD = (0x0030U),    //!< \brief ASPD angle speed register
	REG_AREV = (0x0040U),    //!< \brief AREV angle revolution register
	REG_FSYNC = (0x0050U),    //!< \brief FSYNC frame synchronization register
	REG_MOD_1 = (0x0060U),    //!< \brief MOD_1 interface mode1 register
	REG_SIL = (0x0070U),    //!< \brief SIL register
	REG_MOD_2 = (0x0080U),    //!< \brief MOD_2 interface mode2 register
	REG_MOD_3 = (0x0090U),    //!< \brief MOD_3 interface mode3 register
	REG_OFFX = (0x00A0U),    //!< \brief OFFX offset x
	REG_OFFY = (0x00B0U),    //!< \brief OFFY offset y
	REG_SYNCH = (0x00C0U),    //!< \brief SYNCH synchronicity
	REG_IFAB = (0x00D0U),    //!< \brief IFAB register
	REG_MOD_4 = (0x00E0U),    //!< \brief MOD_4 interface mode4 register
	REG_TCO_Y = (0x00F0U),    //!< \brief TCO_Y temperature coefficient register
	REG_ADC_X = (0x0100U),    //!< \brief ADC_X ADC X-raw value
	REG_ADC_Y = (0x0110U),    //!< \brief ADC_Y ADC Y-raw value
	REG_D_MAG = (0x0140U),    //!< \brief D_MAG angle vector magnitude
	REG_T_RAW = (0x0150U),    //!< \brief T_RAW temperature sensor raw-value
	REG_IIF_CNT = (0x0200U),    //!< \brief IIF_CNT IIF counter value
	REG_T25O = (0x0300U)     //!< \brief T25O temperature 25°c offset value
};

enum BitFieldReg_t
{
	REG_STAT_SRST,
	REG_STAT_SWD,
	REG_STAT_SVR,
	REG_STAT_SFUSE,
	REG_STAT_SDSPU,
	REG_STAT_SOV,
	REG_STAT_SXYOL,
	REG_STAT_SMAGOL,
	REG_STAT_RESERVED,
	REG_STAT_SADCT,
	REG_STAT_SROM,
	REG_STAT_NOGMRXY,
	REG_STAT_NOGMRA,
	REG_STAT_SNR,
	REG_STAT_RDST,

	REG_ACSTAT_ASRST,
	REG_ACSTAT_ASWD,
	REG_ACSTAT_ASVR,
	REG_ACSTAT_ASFUSE,
	REG_ACSTAT_ASDSPU,
	REG_ACSTAT_ASOV,
	REG_ACSTAT_ASVECXY,
	REG_ACSTAT_ASVEGMAG,
	REG_ACSTAT_RESERVED1,
	REG_ACSTAT_ASADCT,
	REG_ACSTAT_ASFRST,
	REG_ACSTAT_RESERVED2,

	REG_AVAL_ANGVAL,
	REG_AVAL_RDAV,

	REG_ASPD_ANGSPD,
	REG_ASPD_RDAS,

	REG_AREV_REVOL,
	REG_AREV_FCNT,
	REG_AREV_RDREV,

	REG_FSYNC_TEMPR,
	REG_FSYNC_FSYNC,

	REG_MOD_1_IIFMOD,
	REG_MOD_1_DSPUHOLD,
	REG_MOD_1_RESERVED1,
	REG_MOD_1_CLKSEL,
	REG_MOD_1_RESERVED2,
	REG_MOD_1_FIRMD,

	REG_SIL_ADCTVX,
	REG_SIL_ADCTVY,
	REG_SIL_ADCTVEN,
	REG_SIL_RESERVED1,
	REG_SIL_FUSEREL,
	REG_SIL_RESERVED2,
	REG_SIL_FILTINV,
	REG_SIL_FILTPAR,

	REG_MOD_2_AUTOCAL,
	REG_MOD_2_PREDICT,
	REG_MOD_2_ANGDIR,
	REG_MOD_2_ANGRANGE,
	REG_MOD_2_RESERVED1,

	REG_MOD_3_PADDRV,
	REG_MOD_3_SSCOD,
	REG_MOD_3_SPIKEF,
	REG_MOD_3_ANG_BASE,

	REG_OFFX_RESERVED1,
	REG_OFFX_XOFFSET,

	REG_OFFY_RESERVED1,
	REG_OFFY_YOFFSET,

	REG_SYNCH_RESERVED1,
	REG_SYNCH_SYNCH,

	REG_IFAB_IFADHYST,
	REG_IFAB_IFABOD,
	REG_IFAB_FIRUDR,
	REG_IFAB_ORTHO,

	REG_MOD_4_IFMD,
	REG_MOD_4_RESERVED1,
	REG_MOD_4_IFABRES,
	REG_MOD_4_HSMPLP,
	REG_MOD_4_TCOXT,

	REG_TCO_Y_CRCPAR,
	REG_TCO_Y_SBIST,
	REG_TCO_Y_TCOYT,

	REG_ADC_X_ADCX,

	REG_ADC_Y_ADCY,

	REG_D_MAG_MAG,
	REG_D_MAG_RESERVED1,

	REG_T_RAW_TRAW,
	REG_T_RAW_RESERVED1,
	REG_T_RAW_TTGL,

	REG_IIF_CNT_IIFCNT,
	REG_IIF_CNT_RESERVED1,

	REG_T25O_T250,
	REG_T25O_RESERVED1,
};
void TLE5012B_Init();
void TLE5012B_GPIO_Init();
void TLE5012B_DeInit();
enum slaveNum responseSlave();
uint16_t fetch_Safety(uint16_t reg);
uint8_t getBitField(BitField_t bitField, uint16_t *bitFValue);
uint8_t sendReceive(uint16_t *sent_data, uint16_t size_of_sent_data, uint16_t *received_data, uint16_t size_of_received_data);
void triggerUpdate();

uint8_t readFromSensor(uint16_t command, uint16_t *data, enum updTypes upd,enum safetyTypes safe);
uint8_t writeToSensor(uint16_t command, uint16_t dataToWrite, bool changeCRC);
uint8_t writeTempCoeffUpdate(uint16_t dataToWrite);
uint8_t checkSafety(uint16_t safety, uint16_t command, uint16_t *readreg, uint16_t length);
void resetSafety();
uint8_t resetFirmware();
uint8_t regularCrcUpdate();
uint8_t getFirstByte(uint16_t twoByteWord);
uint8_t getSecondByte(uint16_t twoByteWord);
uint8_t crc8(uint8_t *data, uint8_t length);
uint8_t crcCalc(uint8_t *crcData, uint8_t length);
double calculateAngleSpeed(double angRange, int16_t rawAngleSpeed, uint16_t firMD, uint16_t predictionVal);
uint8_t readBlockCRC();
uint8_t readSIL(uint16_t *data);
uint8_t readActivationStatus(uint16_t *data, enum updTypes upd, enum safetyTypes safe);
uint8_t readStatus(uint16_t *data,enum updTypes upd, enum safetyTypes safe);
uint8_t readMoreRegisters(uint16_t command, uint16_t *data, enum updTypes upd,enum safetyTypes safe);
uint8_t readRawX(int16_t *data);
uint8_t readRawY(int16_t *data);
uint8_t getAngleValue(double *angleValue);
uint16_t getRawAngleValue(void);
uint8_t getTemperature(double *temperature);
uint8_t getAngleSpeed(double *finalAngleSpeed, int16_t *rawSpeed);
uint8_t getAngleRange(double *angleRange);
uint8_t writeIntMode2(uint16_t dataToWrite);
uint8_t writeIntMode3(uint16_t dataToWrite);
uint8_t writeOffsetX(uint16_t dataToWrite);
uint8_t writeOffsetY(uint16_t dataToWrite);
uint8_t writeSynch(uint16_t dataToWrite);
uint8_t writeIFAB(uint16_t dataToWrite);
uint8_t writeIntMode4(uint16_t dataToWrite);
uint8_t writeTempCoeff(uint16_t dataToWrite);
uint8_t writeActivationStatus(uint16_t dataToWrite);
uint8_t writeIntMode1(uint16_t dataToWrite);
uint8_t writeSIL(uint16_t dataToWrite);
uint8_t writeSlaveNumber(uint16_t dataToWrite);
uint8_t getNumRevolutions(int16_t *numRev, enum updTypes upd, enum safetyTypes safe);
uint8_t readRegMap();
uint8_t writeInterfaceType(enum interfaceType_t iface);
uint8_t setCalibration(enum calibrationMode_t calMode);
#endif /* TLE5012B_TLE5012B_H_ */
