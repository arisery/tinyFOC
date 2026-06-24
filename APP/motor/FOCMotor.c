#include "FOCMotor.h"

float OpenLoop_Voltage=1.6f;

extern PID_t PID_Position, PID_Velocity, PID_Current, PID_Iq, PID_Id;


static int *p_error_arr         = NULL;

/**
 * @brief 修改PID限幅值
 *
 * @param motor 指向电机数据结构的指针
 */
static void SetPIDLimit(MOTOR_DATA *motor,
                        float current_max_out,
                        float current_max_iout,
                        float vel_max_out,
                        float vel_max_iout,
                        float pos_limit)
{
    motor->IdPID->max_out   = CURRENT_PID_MAX_OUT;
    motor->IdPID->max_iout  = CURRENT_PID_MAX_OUT;
    motor->IqPID->max_out   = current_max_out;
    motor->IqPID->max_iout  = current_max_iout;
    motor->VelPID->max_out  = vel_max_out;
    motor->VelPID->max_iout = vel_max_iout;
    motor->PosPID->max_out  = pos_limit;
    motor->PosPID->max_iout = pos_limit;
}

/**
 * @brief 速度开环控制任务
 *
 * 此函数用于执行开环控制任务，根据目标速度计算电机的电角度，并设置电流值。
 *
 * @param motor 指向电机数据结构的指针
 * @target_velocity 目标速度，弧度制
 * @cal_period 计算周期
 */
void OpenControlMode(MOTOR_DATA *motor, float target_velocity,float cal_period)
{

    if (cal_period <= 0 || cal_period > 0.5f)
    {
    	cal_period = 1e-3f;
    }


    motor->components.foc->theta = normalize_angle(motor->components.foc->theta + target_velocity * cal_period); // 固定角度、周期

    FOC_voltage(motor->components.foc, 0.0f, OpenLoop_Voltage, motor->components.foc->theta); // 电压控制
}

/**
 * @brief 获取电机相电流
 *
 * 此函数从 ADC 中读取电机的相电流值，并将其存储在 foc_data 结构体中。
 * 该函数通常在控制循环中调用，以获取实时电流数据。
 *
 * @param motor 指向 foc_data 结构体的指针，该结构体包含电机状态和控制数据。
 */
void GetMotorADC1PhaseCurrent(MOTOR_DATA *motor)
{
	static uint16_t I_a=0,I_b=0,I_c=0,count=0;
    // 三相电流偏置、母线电压换算
	I_a+=motor->components.current->hadc->Instance->JDR3;
	I_b+=motor->components.current->hadc->Instance->JDR2;
	I_c+=motor->components.current->hadc->Instance->JDR1;
	count++;
	if(count==4)
	{

		motor->components.foc->i_a = -((float)(I_a >> 2) - motor->components.current->Ia_offset) * FAC_CURRENT;
		motor->components.foc->i_b = -((float)(I_b >> 2) - motor->components.current->Ib_offset) * FAC_CURRENT;
		motor->components.foc->i_c = -((float)(I_c >> 2) - motor->components.current->Ic_offset) * FAC_CURRENT;
		I_a = 0;
		I_b = 0;
		I_c = 0;
		count=0;
	}


   // motor->components.foc->vbus = ((float)motor->components.current->hadc->Instance->JDR4 * VOLTAGE_TO_ADC_FACTOR);
}
