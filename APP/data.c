/*
 * data.c
 *
 *  Created on: Dec 9, 2025
 *      Author: arisery
 */


#include "data.h"
MOTOR_DATA motor_data           = {
    .components                 = {
        .foc                    = &foc_data,
        .encoder                = &encoder_data,
        .current                = &current_data,
    },
    .state = {
        .State_Mode             = STATE_MODE_IDLE,              // 电机运行状态

    },

	.IdPID=&PID_Id,
	.IqPID=&PID_Iq,
	.VelPID=&PID_Velocity,
	.PosPID=&PID_Position,

};
