/*
 * data.h
 *
 *  Created on: Dec 9, 2025
 *      Author: arisery
 */

#ifndef DATA_H_
#define DATA_H_
#include "FOCMotor.h"
extern MOTOR_DATA motor_data ;
extern PID_t PID_Position, PID_Velocity, PID_Current, PID_Iq, PID_Id;
extern uint16_t RC_ChannelData[20];
extern float RC_Data[10];//用于归一化处理，全部归一到-100~100
#endif /* DATA_H_ */
