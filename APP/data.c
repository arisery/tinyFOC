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
    },
    .parameters = {
        .Rs                     = MOTOR_RS,     // 相电阻
        .Ls                     = MOTOR_LS,     // 相电感
        .flux                   = MOTOR_FLUX, // 磁链
    },
    .Controller                 = {
        .inertia                = MOTOR_INERTIA,                // 转动惯量 [A/(turn/s^2)]，含义为电机轴以1转每秒的加速度运转时需要提供的用于加速消耗的电流，需要根据电机轴重量和所带负载来进行调试。
        .torque_ramp_rate       = MOTOR_CURRENT_RAMP_RATE,      // 电流爬升力矩[Nm/s]
        .vel_ramp_rate          = MOTOR_VEL_RAMP_RATE,          // 转速爬升速度 [(turn/s)/s]
        .traj_vel               = MOTOR_TRAJ_VEL,               // 梯形轨迹控制模式下最大转速 [turn/s]
        .traj_accel             = MOTOR_TRAJ_ACCEL,             // 梯形轨迹控制模式下加速度 [(turn/s)/s]
        .traj_decel             = MOTOR_TRAJ_DECEL,             // 梯形轨迹控制模式下减速度 [(turn/s)/s]
        .torque_const           = MOTOR_TORQUE_CONST,           // 电机转矩常数 [Nm/A]
        .torque_limit           = MOTOR_TORQUE_LIMIT,           // 电机最大转矩 [Nm]
        .vel_limit              = MOTOR_VEL_LIMIT,              // 转速限制值 [turn/s]
        .voltage_limit          = MOTOR_VOLTAGE_LIMIT,          // 电机电压限制值 [V]
        .current_limit          = MOTOR_CURRENT_LIMIT,          // 电机电流限制值 [A]
        .current_ctrl_p_gain    = MOTOR_CURRENT_CTRL_P_GAIN,    // 电流环增益，在校准过程中自动计算得出，也可自行设置 (Auto)
        .current_ctrl_i_gain    = MOTOR_CURRENT_CTRL_I_GAIN,    // 电流环积分增益，在校准过程中自动计算得出，也可自行设置 (Auto)
        .current_ctrl_bandwidth = MOTOR_CURRENT_CTRL_BANDWIDTH, // 电流环带宽[rad/s]，范围 100~2000
        .input_current          = MOTOR_INPUT_CURRENT,          // 目标电流
        .input_torque           = MOTOR_INPUT_TORQUE,           // 目标力矩
        .input_velocity         = MOTOR_INPUT_VELOCITY,         // 目标转速
        .input_position         = MOTOR_INPUT_POSITION,         // 目标位置
        .input_updated          = true,                         // 位置环设定值是否已更新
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
