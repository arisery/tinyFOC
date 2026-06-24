#ifndef FOCMOTOR_H
#define FOCMOTOR_H

#include "general_def.h"
#include "pid.h"
#include "BLDCMotor.h"
#include "Motor_ADC.h"
#include "encoder.h"



typedef enum
{
    CONTROL_MODE_OPEN = 0,          // 速度开环
    CONTROL_MODE_TORQUE = 1,        // 力矩控制模式
    CONTROL_MODE_VELOCITY = 2,      // 速度控制模式
    CONTROL_MODE_POSITION = 3,      // 位置控制模式
    CONTROL_MODE_VELOCITY_RAMP = 4, // 速度梯度控制模式
    CONTROL_MODE_POSITION_RAMP = 5, // 位置梯度控制模式
} CONTROL_MODE;

/**
 * @brief 校准状态模式
 */
typedef enum
{
    SUB_STATE_IDLE = 0,  // 检测空闲状态
    CURRENT_CALIBRATING, // 电流校准状态
    RSLS_CALIBRATING,    // 电阻电感编码器校准状态
    FLUX_CALIBRATING,    // 磁链校准状态
} SUB_STATE;

typedef enum
{
    CS_STATE_IDLE = 0,
    CS_MOTOR_R_START,
    CS_MOTOR_R_LOOP,
    CS_MOTOR_R_END,
    CS_MOTOR_L_START,
    CS_MOTOR_L_LOOP,
    CS_MOTOR_L_END,
    CS_DIR_PP_START,
    CS_DIR_PP_LOOP,
    CS_DIR_PP_END,
    CS_ENCODER_START,
    CS_ENCODER_CW_LOOP,
    CS_ENCODER_CCW_LOOP,
    CS_ENCODER_END,
    CS_REPORT_OFFSET_LUT,
} CS_STATE;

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
 * @brief 故障状态模式
 */
typedef enum
{
    FAULT_STATE_NORMAL = 0,       // 正常
    FAULT_STATE_OVER_CURRENT,     // 过流
    FAULT_STATE_OVER_VOLTAGE,     // 过压
    FAULT_STATE_UNDER_VOLTAGE,    // 欠压
    FAULT_STATE_OVER_TEMPERATURE, // 过温
    FAULT_STATE_SPEEDING,         // 超速
} FAULT_STATE;


/**
 * @brief 电机数据类型定义
 */
typedef struct
{
    FOC_DATA *foc;         // 电机数据
    ENCODER_DATA *encoder; // 编码器数据
    CURRENT_DATA *current; // 电流数据
} MOTOR_COMPIONENTS;


/**
 * @brief 电机状态类型定义
 */
typedef struct
{
    STATE_MODE State_Mode;     // 运行状态
    CONTROL_MODE Control_Mode; // 闭环类型
    SUB_STATE Sub_State;       // 检测模式
    CS_STATE Cs_State;         // 检测流程
    FAULT_STATE Fault_State;   // 故障状态

    FOC_MODE Main_Mode;         //主状态
    RUNNING_MODE Running_Mode;  // 运行模式
} MOTOR_STATE;

typedef struct
{
    MOTOR_COMPIONENTS components; // 电机组件
    MOTOR_STATE state;            // 电机状态
    float input_position;         // 输入位置
    PID_t *IqPID;  // 控制电流环IQ的PID控制器
    PID_t *IdPID;  // 控制电流环ID的PID控制器
    PID_t *VelPID; // 控制电机速度的PID控制器
    PID_t *PosPID; // 控制电机位置的PID控制器
} MOTOR_DATA;

extern MOTOR_DATA motor_data;

void GetMotorADC1PhaseCurrent(MOTOR_DATA *motor); // 获取电流

void OpenControlMode(MOTOR_DATA *motor, float target_velocity,float cal_period);
#endif                                            // FOCMOTOR_H


