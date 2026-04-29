#ifndef FOCMOTOR_H
#define FOCMOTOR_H

#include "general_def.h"
#include "pid.h"
#include "BLDCMotor.h"
#include "Motor_ADC.h"
#include "encoder.h"




/**
 * @brief 电机状态模式
 */
typedef enum
{
    STATE_MODE_IDLE = 0,  // 空闲模式
    STATE_MODE_DETECTING, // 检测模式
    STATE_MODE_RUNNING,   // 运行模式
    STATE_MODE_GUARD,     // 守护模式
} STATE_MODE;


typedef enum {
	MODE_IDLE = 0,// 空闲模式
	MODE_CALI = 1,// 校准模式
	MODE_RUNNING = 2,// 运行模式

}FOC_MODE;
typedef enum {

	FOC_OPENLOOP=0,
	FOC_CURRENT=1,
	FOC_VECILOTY=2,
	FOC_POSITION=3,
    FOC_IDLE=4,
}RUNNING_MODE;

/**
 * @brief 电机数据类型定义
 */
typedef struct
{
    FOC_DATA *foc;         // 电机数据
    ENCODER_DATA *encoder; // 编码器数据
    CURRENT_DATA *current; // 电流数据
} MOTOR_COMPIONENTS;


typedef struct
{
    float inertia;              // [A/(turn/s^2)]
    float torque_ramp_rate;     // [Nm/s]
    float vel_ramp_rate;        // [(turn/s)/s]
    float traj_vel;             // [turn/s]
    float traj_accel;           // [(turn/s)/s]
    float traj_decel;           // [(turn/s)/s]
    float vel_limit;            // [turn/s]
    float torque_const;         // [Nm/A]
    float torque_limit;         // [Nm]
    float current_limit;        // [A]
    float voltage_limit;        // [V]
    float current_ctrl_p_gain;  // (Auto)
    float current_ctrl_i_gain;  // (Auto)
    int current_ctrl_bandwidth; // [rad/s] Current loop bandwidth 100~2000

    float input_position; // 输入位置
    float input_velocity; // 输入速度
    float input_torque;   // 输入力矩
    float input_current;  // 输入电流

    float pos_setpoint;    // 位置设定值
    float vel_setpoint;    // 速度设定值
    float torque_setpoint; // 力矩设定值

    volatile bool input_updated; // 输入位置更新标志
} MOTOR_CONTROLLER;

/**
 * @brief 电机状态类型定义
 */
typedef struct
{
    STATE_MODE State_Mode;     // 运行状态


    FOC_MODE Main_Mode;         //主状态
    RUNNING_MODE Running_Mode;  // 运行模式
} MOTOR_STATE;

typedef struct
{
    MOTOR_COMPIONENTS components; // 电机组件
    MOTOR_STATE state;            // 电机状态

    MOTOR_CONTROLLER Controller;  // 电机控制器

    PID_t *IqPID;  // 控制电流环IQ的PID控制器
    PID_t *IdPID;  // 控制电流环ID的PID控制器
    PID_t *VelPID; // 控制电机速度的PID控制器
    PID_t *PosPID; // 控制电机位置的PID控制器
} MOTOR_DATA;

extern MOTOR_DATA motor_data;
void Init_Motor_No_Calib(MOTOR_DATA *motor);      // 不校准
void Init_Motor_Calib(MOTOR_DATA *motor);         // 校准
void GetMotorADC1PhaseCurrent(MOTOR_DATA *motor); // 获取电流
void TempResultTask(MOTOR_DATA *motor);           // 温度获取任务
void MotorStateTask(MOTOR_DATA *motor);           // FOC运行任务
void MotorGuardTask(MOTOR_DATA *motor);           // FOC守护任务
void OpenControlMode(MOTOR_DATA *motor, float target_velocity,float cal_period);
#endif                                            // FOCMOTOR_H


