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
        .Control_Mode           = CONTROL_MODE_OPEN,            // 电机控制模式
        .Sub_State              = SUB_STATE_IDLE,               // 电机主校准状态
        .Cs_State               = CS_STATE_IDLE,                // 电机子校准状态
        .Fault_State            = FAULT_STATE_NORMAL,           // 电机故障状态
        .Main_Mode              = MODE_IDLE,                    // 主状态（空闲）
        .Running_Mode           = FOC_IDLE,                     // 运行模式（空闲）
    },
	.IdPID=&PID_Id,
	.IqPID=&PID_Iq,
	.VelPID=&PID_Velocity,
	.PosPID=&PID_Position,
//    .IqPID                      = {
//        // 电流环IQ参数
//        .mode                   = PID_POSITION,
//        .Kp                     = MOTOR_IQ_PID_KP,
//        .Ki                     = MOTOR_IQ_PID_KI,
//        .Kd                     = MOTOR_IQ_PID_KD,
//        .max_out                = IQ_PID_MAX_OUT,
//        .max_iout               = IQ_PID_MAX_IOUT,
//    },
//    .IdPID                      = {
//        // 电流环ID参数
//        .mode                   = PID_POSITION,
//        .Kp                     = MOTOR_ID_PID_KP,
//        .Ki                     = MOTOR_ID_PID_KI,
//        .Kd                     = MOTOR_ID_PID_KD,
//        .max_out                = ID_PID_MAX_OUT,
//        .max_iout               = ID_PID_MAX_IOUT,
//    },
//    .VelPID                     = {
//        // 转速环PID参数
//        .mode                   = PID_POSITION,
//        .Kp                     = MOTOR_VEL_PID_KP,
//        .Ki                     = MOTOR_VEL_PID_KI,
//        .Kd                     = MOTOR_VEL_PID_KD,
//        .max_out                = VEL_PID_MAX_OUT,
//        .max_iout               = VEL_PID_MAX_IOUT,
//    },
//    .PosPID                     = {
//        // 位置环PID参数
//        .mode                   = PID_POSITION,
//        .Kp                     = MOTOR_POS_PID_KP,
//        .Ki                     = MOTOR_POS_PID_KI,
//        .Kd                     = MOTOR_POS_PID_KD,
//        .max_out                = POS_PID_MAX_OUT,
//        .max_iout               = POS_PID_MAX_IOUT,
//    },
};
