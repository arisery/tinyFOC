/*
 * User.c
 *
 *  Created on: May 23, 2025
 *      Author: arisery
 */

#include "User.h"

/**********   C  ************** */
#include "stdio.h"

/********HAL************** */
// #include "main.h"
#include "stm32g431xx.h"

/************Third part***************** */
#include "cmsis_os.h"
/***************User********************* */
#include "Algorithms_Lib.h"
#include "bsp_can.h"
#include "FOCMotor.h"
#include "simulation_IIC.h"
#include "tinyprintf.h"
#include "DRV8353S.h"
#include "vofa.h"
#include "remotecontroller.h"
#include "PlayAudio.h"
#include "encoder.h"
#include "data.h"
#include "phase_map_autotune.h"
#include "PID.h"
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */

// extern FDCAN_HandleTypeDef hfdcan1;
// extern UART_HandleTypeDef huart1;
// extern UART_HandleTypeDef huart3;
// extern RNG_HandleTypeDef hrng;
extern TIM_HandleTypeDef htim3;

uint8_t RC_deal(MOTOR_DATA*data);
//PUTCHAR_PROTOTYPE
//{
//	/* Place your implementation of fputc here */
//	/* e.g. write a character to the USART */
//	huart1.Instance->TDR = (uint8_t) ch;
//
//	/* Loop until the end of transmission */
//	while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
//	{
//	}
//
//	return ch;
//}

uint8_t u_buf[100];
char ptrTaskList[500];
#define print(...)  HAL_UART_Transmit(&huart1,u_buf,sprintf((char*)u_buf,__VA_ARGS__),10);

float PID_Parameter[3] = { 3, 1, 0 };
PID_t PID_Position, PID_Velocity, PID_Current, PID_Iq, PID_Id;
//float PID_Parameter_Id[3]={3,1,0};
//float PID_Parameter_Iq[3]={3,1,0};
float PID_Parameter_Id[3] = { 0.2, 0.2, 0 };
float PID_Parameter_Iq[3] = { 0.2, 0.2, 0 };
float PID_Parameter_veciloty[3] = { 0.1, 0.00051, 0 };
float PID_Parameter_angle[3] = { 0.01, 0.03, 0 };
uint32_t randnum;
uint16_t DRV_RegData[8] = { 0 };
uint16_t ADC1_Data[7], ADC2_Data[4];
uint16_t DRV_reg6 = 0x2c3;
float FOC_Set_velocity = 0;
LOW_PASS_FILTER_Typedef I_a_filter, I_b_filter, I_c_filter, I_d_filter, I_q_filter;
LOW_PASS_FILTER_Typedef filter_veciloty_rpm, filter_veciloty_rad; //转速的低通器
float user_Iq_set = 1.2, user_velocity = 3, user_mec_angle = 180;
float user_Vq_set = 1.2;

#define PHASE_MAP_AUTOTUNE_ON_BOOT 0

static void User_CAN_PID_Register(void)
{
	BSP_CAN_RegisterPidGroup(0x201, &PID_Position, PID_Parameter_angle, 1U);
	BSP_CAN_RegisterPidGroup(0x211, &PID_Velocity, PID_Parameter_veciloty, 1U);
	BSP_CAN_RegisterPidGroup(0x221, &PID_Iq, PID_Parameter_Iq, 1U);
	BSP_CAN_RegisterPidGroup(0x231, &PID_Id, PID_Parameter_Id, 1U);
}

void UserTask(void const *argument)
{
	/* USER CODE BEGIN UserTask */
	extern TIM_HandleTypeDef htim16;
	extern DMA_HandleTypeDef hdma_adc1;
	extern ENCODER_DATA encoder_data;

	uint8_t regcount = 0;
	init_printf(NULL, (putcf) putc);
	//PID初始化
	PID_Init(&PID_Position, PID_POSITION, PID_Parameter_angle, 10.0f, 5.0f);
	PID_Init(&PID_Velocity, PID_POSITION, PID_Parameter_veciloty, 8.0f, 1.0f);
//	PID_Init(&PID_Iq, PID_POSITION, PID_Parameter_Iq, 3.0f, 2.7f);
//	PID_Init(&PID_Id, PID_POSITION, PID_Parameter_Id, 2.0f, 2.7f);
	PID_Init(&PID_Iq, PID_POSITION, PID_Parameter_Iq, 3.0f, 2.0f);
	PID_Init(&PID_Id, PID_POSITION, PID_Parameter_Id, 3.0f, 2.0f);
	//低通滤波器初始化
	low_pass_filter_init(&I_a_filter, 0.02, 0.00001);
	low_pass_filter_init(&I_b_filter, 1, 0.00001);
	low_pass_filter_init(&I_c_filter, 1, 0.00001);
	low_pass_filter_init(&I_d_filter, 1, 0.00001);
	low_pass_filter_init(&I_q_filter, 1, 0.00001);

	low_pass_filter_init(&filter_veciloty_rpm, 0.02, 0.001);
	low_pass_filter_init(&filter_veciloty_rad, 0.02, 0.001);
	BSP_CAN_init();
//	User_CAN_PID_Register();
	//遥控 串口初始化
	UART_IDLE_DMA_Init();
	encoder_data.init();

	//MX_ADC2_Init();
	//开始ADC
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
	HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
	HAL_RNG_GenerateRandomNumber(&hrng, &randnum);
	//TIM16中断回调函数注册 中断频率200Hz
	HAL_TIM_RegisterCallback(&htim16, HAL_TIM_PERIOD_ELAPSED_CB_ID, TIM16_Handle);
	
	//TIM1设置ARR为80K频率的数值，PWM形式为中心对其，因此PWM频率40KHz，CH1CH2为PWM输出，CH4作为ADC2的触发源
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
	//配置电机基础模式
	motor_data.state.Main_Mode = MODE_IDLE;
	motor_data.state.Running_Mode = FOC_IDLE;
	//DRV使能
	HAL_GPIO_WritePin(MOTOR_ENABLE_GPIO_Port, MOTOR_ENABLE_Pin, GPIO_PIN_SET); 
	HAL_Delay(1000); //上电延时给DRV做准�?

	//开启ADC注入中断  中断回调函数对三相电流进行计�?
	HAL_ADCEx_InjectedStart_IT(&hadc2);
	HAL_Delay(2000);	//等待校准完成

	Foc_Pwm_Start();
	//DRV8353S使能
	DRV_Write(0x06, DRV_reg6);
	HAL_Delay(100);

#if PHASE_MAP_AUTOTUNE_ON_BOOT
	{
		PHASE_MAP_TUNE_CONFIG pm_cfg;
		PHASE_MAP_TUNE_RESULT pm_result;
		PHASE_MAP_TUNE_STATUS pm_status;

		PhaseMapAutotune_DefaultConfig(&pm_cfg);
		pm_cfg.force_relearn = 0U;

		pm_status = PhaseMapAutotune_LoadOrRun(&encoder_data, &foc_data, &pm_cfg, &pm_result);
		if (pm_status < 0)
		{
			motor_data.state.State_Mode = STATE_MODE_GUARD;
			PhaseMapAutotune_FailSafeStop();
		}
	}
#endif

	//开启ADC1 DMA数据搬运
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*) ADC1_Data, 6);
	//使能DMA中断
	__HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT|DMA_IT_TC);
	HAL_TIM_Base_Start(&htim15);
	HAL_Delay(100);
	//motor_data.state.Sub_State=SUB_STATE_IDLE;
	//使能TIM3中断 用于PID与角度计�?10KHz
	HAL_TIM_Base_Start_IT(&htim3);	//
	HAL_Delay(200);
	
	FOC_Set_velocity = 6;
	HAL_TIM_Base_Start_IT(&htim16);

	/* Infinite loop */
	for (;;)
	{
		RC_deal(&motor_data);
//	  if(HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &CAN_TXHeader,CANTX))
//	  {
//
////		  HAL_UART_Transmit(&huart1,(uint8_t*)"CAN to FIFO Fail.\r\n",20,10);
//
//	  }
//	  else
//	  {
//		  CANTX[0]++;
////		  HAL_UART_Transmit(&huart1,(uint8_t*)"CAN to FIFO Success.\r\n",23,10);
//
//	  }
//	  HAL_UART_Transmit(&huart1, (uint8_t*)"running!\r\n", 10, 10);
//	  HAL_UART_Transmit(&huart1,(uint8_t*)&PID_Current.out,4,10);
//	  HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 10);
//	  DRV_Read(regcount, &DRV_RegData[regcount]);
		// taskEXIT_CRITICAL();

		// tfp_printf("IIC Angle:%d\r\n",angle_abs);
//	  HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 10);

		//LED1_TOGGLE();
		//print("pid out:%f\r\n",PID_Current.out);
		//  DRV_Read(regcount, &DRV_RegData[regcount]);
		// tfp_printf("reg%d :0x%x\r\n",regcount, DRV_RegData[regcount]);
//	  regcount++;
//
//	  if(regcount==7)
//	  {
//		  regcount=0;
//		  DRV_Write(0x06, DRV_reg6);
//	  }

		osDelay(15);
	}
	/* USER CODE END UserTask */
}

uint16_t spi_tx[2] = { 0x8021, 0x5555 };

uint16_t spi_rx[4] = { 0 };

void EncoderTask(void const *argument)
{
	/* USER CODE BEGIN EncoderTask */

	uint8_t IIC_check = 0;

	//iic_init();
	/* Infinite loop */
	for (;;)
	{
		// vPortEnterCritical();

		//		portSET_INTERRUPT_MASK_FROM_ISR();


		//		vPortSetBASEPRI(0);

		IIC_check = 2;
		if (IIC_check == 2)
		{

			LED2_ON();

		}
		IIC_check = 0;
		LED2_OFF();
		// vPortExitCritical();
		osDelay(1);
	}
	/* USER CODE END EncoderTask */
}
uint8_t RC_deal(MOTOR_DATA*data)
{
	static uint8_t ModeChangeCount = 0;
	if (RC_ChannelData[switch_ch2] == switch_up)
	{
		if (data->state.Main_Mode!=MODE_IDLE)
		{
			ModeChangeCount++;
			if (ModeChangeCount == 5)
			{
				data->state.Main_Mode=MODE_IDLE;

				ModeChangeCount = 0;
			}
		}
		else
		{
			ModeChangeCount = 0;
		}

	}
	else if (RC_ChannelData[switch_ch2] == switch_down)
	{
		if (data->state.Main_Mode != MODE_RUNNING)
		{
			ModeChangeCount++;
			if (ModeChangeCount == 5)
			{
				data->state.Main_Mode = MODE_RUNNING;
				ModeChangeCount = 0;
			}
		}
		else
		{
			ModeChangeCount = 0;
			switch (RC_ChannelData[switch_ch4])
			{
				case switch_up:
				{
					data->state.Running_Mode=FOC_CURRENT;
					break;
				}
				case switch_mid:
				{
					data->state.Running_Mode=FOC_VECILOTY;
					break;
				}
				case switch_down:
				{
					data->state.Running_Mode=FOC_POSITION;
					break;
				}
				default:
				{
					data->state.Running_Mode=FOC_OPENLOOP;
				}

			}
		}
	}
	float radius_left=sqrtf((RC_Data[3]*RC_Data[3])+(RC_Data[2]*RC_Data[2]));
	if(radius_left>30)
	{
		float theta_left=asin(RC_Data[3]/radius_left);
		if(RC_Data[2]<0&&RC_Data[3]>0)
		{
			theta_left=(PI-theta_left);
		}
		else if(RC_Data[2]<0&&RC_Data[3]<0)
		{
			theta_left=(-theta_left-PI);
		}
		data->Controller.input_position=theta_left;
	}

	return 0;

}

void TIM3_Handle()	 //10k
{
	static int TIM3_count = 0;


	//extern FOC_DATA foc_data;
	LED1_ON();
	//保存机械角度
	encoder_data.last_mec_angle = encoder_data.mec_angle;
	//获取新的编码器原始�?
	encoder_data.raw = encoder_data.get_raw_angle();
	//将编码器值转化为机械角度
	encoder_data.mec_angle = encoder_data.raw * RAW_ENCODER_TO_ANGLE;
	//计算电角�?
	if (encoder_data.raw <= MOTOR_OFFSET)
	{
		encoder_data.elec_angle_degree = ((encoder_data.raw + ELE_REVOLUTION_VALUE - MOTOR_OFFSET)
				% ELE_REVOLUTION_VALUE) * ELE_ENCODER_TO_ANGLE;
	}
	else
	{
		encoder_data.elec_angle_degree = ((encoder_data.raw - MOTOR_OFFSET) % ELE_REVOLUTION_VALUE)
				* ELE_ENCODER_TO_ANGLE;
	}
	//把角度制电角度转换为弧度�?
	encoder_data.elec_angle_rad = encoder_data.elec_angle_degree * CONST_DEGREE_TO_RAD;
	//计算圈数
	float temp = 0;
	temp = encoder_data.mec_angle - encoder_data.last_mec_angle;

	if (temp > 180)
	{
		encoder_data.round--;
		temp -= 360;

	}
	else if (temp < -180)
	{
		encoder_data.round++;
		temp += 360;
	}
	//对旋转速度进行滤波
	low_pass_filter(&filter_veciloty_rad, temp * CONST_DEGREE_TO_RAD);
	//得出滤波后的弧度制速度
	encoder_data.veciloty_rad = filter_veciloty_rad.output * 1000;
	//计算转�?
	encoder_data.veciloty_rpm = encoder_data.veciloty_rad * CONST_RAD_TO_RPM;
	TIM3_count = 0;

	low_pass_filter(&I_a_filter, motor_data.components.foc->i_a);

//	OpenControlMode(&motor_data, FOC_Set_velocity);
	float id = control_tick();
	OpenControlMode(&motor_data, 300,0.0001);
	return;
	if (motor_data.state.Main_Mode == MODE_RUNNING)
	{
		switch (motor_data.state.Running_Mode)
		{
		case FOC_CURRENT:
		{
			user_Iq_set=RC_Data[0]/30.0f;
			FOC_current(motor_data.components.foc, id, user_Iq_set, encoder_data.elec_angle_rad, 0);
			break;
		}
		case FOC_VECILOTY:
		{
			user_velocity=RC_Data[1]/5.0f;
			PID_Calc(&PID_Velocity, encoder_data.veciloty_rad, user_velocity);
			FOC_current(motor_data.components.foc, id, PID_Velocity.out, encoder_data.elec_angle_rad, 0);
			break;
		}	
		case FOC_POSITION:
		{
			user_mec_angle=motor_data.Controller.input_position*360.0f/(2*PI);
			PID_Calc(&PID_Position, encoder_data.mec_angle, user_mec_angle);
			//	PID_Position.out = 0;
			PID_Calc(&PID_Velocity, encoder_data.veciloty_rad, PID_Position.out);
			//	PID_Velocity.out = 0;	//0.6

			FOC_current(motor_data.components.foc, id, PID_Velocity.out, encoder_data.elec_angle_rad, 0);
			break;
		}
		default:
		{
			FOC_voltage(motor_data.components.foc, 0, user_Vq_set, encoder_data.elec_angle_rad);
			break;
		}
			
		}
	

	}

	TIM3_count++;

	LED1_OFF();
}
void TIM16_Handle()	//200Hz
{
	Vofa_Packet(); // 生成并发送数据包
}

/**
 * @brief ADC1 电流采样完成回调函数
 *
 * 电流采样频率20khz
 *
 * @param hadc 传入�?ADC1
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{

	// 更新事件触发�?
	// UNUSED(motor_data.components.current->hadc);
	// 检查完成转换的 ADC 是否�?ADC1
	if (hadc == &hadc2)
	{

		GetMotorADC1PhaseCurrent(&motor_data);
		// GetMotor_Angle(motor_data.components.encoder);
//		MotorStateTask(&motor_data);

	}

}
