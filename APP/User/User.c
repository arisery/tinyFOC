/*
 * User.c
 *
 *  Created on: May 23, 2025
 *      Author: arisery
 */


#include "User.h"
#include "PID.h"
#include "stdio.h"

#include "Algorithms_Lib.h"
#include "FOCMotor.h"
#include "simulation_IIC.h"
#include "tinyprintf.h"
#include "DRV8353S.h"
#include "vofa.h"
#include "TLE5012B.h"
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */


extern FDCAN_HandleTypeDef hfdcan1;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;
extern RNG_HandleTypeDef hrng;
extern TIM_HandleTypeDef htim3;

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
FDCAN_TxHeaderTypeDef CAN_TXHeader;
FDCAN_RxHeaderTypeDef CAN_RXHeader;
uint8_t CANTX[8]={0x99,0x88,0x77,0x66,0x55,0x44,0x66,0x77};
uint8_t CANRX[8]={0};
PID_t PID_Position,PID_Velocity,PID_Current,PID_Iq,PID_Id;
float PID_Parameter[3]={3,1,0};
float PID_Parameter_Id[3]={3,1,0};
float PID_Parameter_Iq[3]={3,1,0};
float PID_Parameter_veciloty[3]={0.1,0.00051,0};
float PID_Parameter_angle[3]={3,0.03,0};
uint32_t randnum;
uint16_t DRV_RegData[8]={0};
uint16_t ADC1_Data[7],ADC2_Data[4];
uint16_t DRV_reg6=0x2c3;
float FOC_Set_velocity=0;
LOW_PASS_FILTER_Typedef I_a_filter,I_b_filter,I_c_filter,I_d_filter,I_q_filter;
LOW_PASS_FILTER_Typedef filter_veciloty_rpm,filter_veciloty_rad;//转速的低通器
float user_Iq_set=3,user_velocity=3,user_mec_angle=180;
void UserTask(void const * argument)
{
  /* USER CODE BEGIN UserTask */
	extern TIM_HandleTypeDef htim16;
	extern DMA_HandleTypeDef hdma_adc1;
	uint8_t regcount=0;
	init_printf(NULL,(putcf)putc);
	FDCAN_FilterTypeDef FDCAN_Filter;

	FDCAN_Filter.IdType=FDCAN_STANDARD_ID;
	FDCAN_Filter.FilterIndex=0;
	FDCAN_Filter.FilterType=FDCAN_FILTER_RANGE;
	FDCAN_Filter.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
	FDCAN_Filter.FilterID1=0;
	FDCAN_Filter.FilterID2=0x7FF;
	HAL_FDCAN_ConfigFilter(&hfdcan1,&FDCAN_Filter);
	CAN_TXHeader.IdType=FDCAN_STANDARD_ID;
	CAN_TXHeader.Identifier=0xCE;
	CAN_TXHeader.DataLength=8;
	CAN_TXHeader.FDFormat=FDCAN_CLASSIC_CAN;
	CAN_TXHeader.MessageMarker=0x00;
	CAN_TXHeader.TxFrameType=FDCAN_DATA_FRAME;
	CAN_TXHeader.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
	CAN_TXHeader.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
	CAN_TXHeader.BitRateSwitch=FDCAN_BRS_OFF;
	HAL_FDCAN_Start(&hfdcan1);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_TX_COMPLETE, FDCAN_TX_BUFFER0);
//	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, FDCAN_TX_BUFFER1);
	//__HAL_FDCAN_ENABLE_IT(&hfdcan1,FDCAN_IT_LIST_RX_FIFO0);
	//MX_ADC2_Init();
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
	HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

	PID_Init(&PID_Position, PID_POSITION, PID_Parameter_angle, 10.0f, 5.0f);
	PID_Init(&PID_Velocity, PID_POSITION, PID_Parameter_veciloty, 0.4f, 0.3f);
	PID_Init(&PID_Iq, PID_POSITION, PID_Parameter_Iq, 3.0f, 2.7f);
	PID_Init(&PID_Id, PID_POSITION, PID_Parameter_Id, 2.0f, 2.7f);
	HAL_RNG_GenerateRandomNumber(&hrng, &randnum);

	HAL_TIM_RegisterCallback(&htim16,HAL_TIM_PERIOD_ELAPSED_CB_ID,TIM16_Handle);
	low_pass_filter_init(&I_a_filter, 0.02, 0.00001);
	low_pass_filter_init(&I_b_filter, 1, 0.00001);
	low_pass_filter_init(&I_c_filter, 1, 0.00001);
	low_pass_filter_init(&I_d_filter, 1, 0.00001);
	low_pass_filter_init(&I_q_filter, 1, 0.00001);

	low_pass_filter_init(&filter_veciloty_rpm,0.02,0.001);
	low_pass_filter_init(&filter_veciloty_rad,0.02,0.001);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
	motor_data.state.State_Mode=STATE_MODE_DETECTING;
	motor_data.state.Sub_State=SUB_STATE_IDLE;
	HAL_GPIO_WritePin(MOTOR_ENABLE_GPIO_Port, MOTOR_ENABLE_Pin, GPIO_PIN_SET);//DRV使能
	HAL_Delay(1000);//上电延时给DRV做准备
	//motor_data.state.Sub_State=CURRENT_CALIBRATING;
	HAL_ADCEx_InjectedStart_IT(&hadc2);
	HAL_Delay(2000);//等待校准完成
	Foc_Pwm_Start();
	DRV_Write(0x06, DRV_reg6);
	HAL_Delay(100);
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADC1_Data, 6);
	__HAL_DMA_DISABLE_IT(&hdma_adc1,DMA_IT_HT|DMA_IT_TC);
	HAL_TIM_Base_Start(&htim15);
	HAL_Delay(100);
	//motor_data.state.Sub_State=SUB_STATE_IDLE;

	HAL_TIM_Base_Start_IT(&htim3);//
	HAL_Delay(200);
	/**开启ADC注入中断**/
	FOC_Set_velocity=6;
	HAL_TIM_Base_Start_IT(&htim16);



  /* Infinite loop */
  for(;;)
  {
	  if(HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &CAN_TXHeader,CANTX))
	  {
		  HAL_UART_Transmit(&huart1,(uint8_t*)"CAN Transmit Fail.\r\n",20,10);
	  }
	  else
	  {
		  HAL_UART_Transmit(&huart1,(uint8_t*)"CAN Transmit Success.\r\n",23,10);
	  }
	  HAL_UART_Transmit(&huart1, (uint8_t*)"running!\r\n", 10, 10);
	  HAL_UART_Transmit(&huart1,(uint8_t*)&PID_Current.out,4,10);
	  HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 10);
	  DRV_Read(regcount, &DRV_RegData[regcount]);
	 // taskEXIT_CRITICAL();



	  tfp_printf("IIC Angle:%d\r\n",angle_abs);
	  HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 10);

	  //LED1_TOGGLE();
	  //print("pid out:%f\r\n",PID_Current.out);
	 //  DRV_Read(regcount, &DRV_RegData[regcount]);
	  tfp_printf("reg%d :0x%x\r\n",regcount, DRV_RegData[regcount]);
	  regcount++;

	  if(regcount==7)
	  {
		  regcount=0;
		  DRV_Write(0x06, DRV_reg6);
	  }

	  osDelay(1000);
  }
  /* USER CODE END UserTask */
}

uint16_t spi_tx[2]={0x8021,0x5555};

uint16_t spi_rx[4]={0};
void EncoderTask(void const * argument)
{
 /* USER CODE BEGIN EncoderTask */

	uint8_t IIC_check=0;

	//iic_init();
	/* Infinite loop */
	for (;;)
	{
		vPortEnterCritical();

		//		portSET_INTERRUPT_MASK_FROM_ISR();
//		IIC_check += I2C_ReadReg(0x06 << 1, 0x03, &angle[0]);
//		IIC_check += I2C_ReadReg(0x06 << 1, 0x04, &angle[1]);

		//		vPortSetBASEPRI(0);

		IIC_check=2;
		if (IIC_check == 2)
		{

			LED2_ON();



		}
		IIC_check=0;
		LED2_OFF();
		vPortExitCritical();
		osDelay(1);
	}
 /* USER CODE END EncoderTask */
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  /* Prevent unused argument(s) compilation warning */
	HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &CAN_RXHeader, CANRX);
	//LED2_TOGGLE();
	HAL_UART_Transmit_IT(&huart1, (uint8_t*)"CAN Revice\r\n", 12);
	/* NOTE: This function Should not be modified, when the callback is needed,
            the HAL_FDCAN_RxFifo0Callback could be implemented in the user file
   */
}
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  /* Prevent unused argument(s) compilation warning */
	HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO1, &CAN_RXHeader, CANRX);
	//LED2_TOGGLE();
	HAL_UART_Transmit_IT(&huart1, (uint8_t*)"CAN Revice\r\n", 12);
	/* NOTE: This function Should not be modified, when the callback is needed,
            the HAL_FDCAN_RxFifo0Callback could be implemented in the user file
   */
}
void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t BufferIndexes)
{
	HAL_UART_Transmit_IT(&huart1,(uint8_t*) "CAN Send\r\n", 10);
}
void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t TxEventFifoITs)
{
	HAL_UART_Transmit_IT(&huart1, (uint8_t*)"aaaaa!\r\n", 8);
}
void TIM3_Handle()//10k
{
	static int TIM3_count=0;

	//extern FOC_DATA foc_data;
	LED1_ON();
	float position=HAL_RNG_ReadLastRandomNumber(&hrng)/65537;
//	PID_Calc(&PID_Position,(position+3)*1.005f,position );
//	PID_Calc(&PID_Velocity,(PID_Position.out+0.337)/1.223f,PID_Position.out);
//	PID_Calc(&PID_Current,(PID_Velocity.out+1.371)*2.155,PID_Velocity.out);
//	position*=1.12f;
	//motor_data.components.foc->i_a=sin(position);
	//motor_data.components.foc->i_b=sin(PID_Velocity.out);
//	PID_Calc(&PID_Position, (position + 3) * 1.005f, position);
//	PID_Calc(&PID_Velocity, (PID_Position.out + 0.337) / 1.223f, PID_Position.out);
	//PID_Calc(&PID_Current,(PID_Velocity.out+1.371)*2.155,PID_Velocity.out);
	HAL_RNG_GenerateRandomNumber_IT(&hrng);
	//LED2_TOGGLE();


	//PID_Calc(&PID_Velocity, (PID_Position.out + 0.337) / 1.223f, PID_Position.out);
	low_pass_filter(&I_a_filter, motor_data.components.foc->i_a);

	//OpenControlMode(&motor_data, FOC_Set_velocity);
	PID_Calc(&PID_Position, encoder_data.mec_angle, user_mec_angle);
	PID_Calc(&PID_Velocity, encoder_data.veciloty_rad, PID_Position.out);

	//FOC_voltage(motor_data.components.foc, 0, user_Iq_set, encoder_data.elec_angle_rad);
	FOC_current(motor_data.components.foc, 0, PID_Velocity.out, encoder_data.elec_angle_rad, 0);
	TIM3_count++;
	if(TIM3_count==2)
	{
		//angle_abs = ((uint16_t) angle[0] << 6) | ((uint16_t) angle[1] >> 2);
		angle_abs=getRawAngleValue();
		//sendReceive(spi_tx, 1, spi_rx, 2);
		encoder_data.last_mec_angle=encoder_data.mec_angle;
		encoder_data.raw = angle_abs;
		encoder_data.mec_angle = encoder_data.raw * RAW_ENCODER_TO_ANGLE;
		if (encoder_data.raw <= MOTOR_OFFSET)
		{
			encoder_data.elec_angle_degree = ((encoder_data.raw + ELE_REVOLUTION_VALUE - MOTOR_OFFSET) % ELE_REVOLUTION_VALUE) * ELE_ENCODER_TO_ANGLE;
		}
		else
		{
			encoder_data.elec_angle_degree = ((encoder_data.raw - MOTOR_OFFSET) % ELE_REVOLUTION_VALUE) * ELE_ENCODER_TO_ANGLE;
		}
		encoder_data.elec_angle_rad=encoder_data.elec_angle_degree*CONST_DEGREE_TO_RAD;
		float temp=0;
		temp=encoder_data.mec_angle-encoder_data.last_mec_angle;

		if(temp>180)
		{
			encoder_data.round--;
			temp-=360;

		}
		else if(temp<-180)
		{
			encoder_data.round++;
			temp+=360;
		}
		low_pass_filter(&filter_veciloty_rad,temp*CONST_DEGREE_TO_RAD);
		encoder_data.veciloty_rad=filter_veciloty_rad.output*1000;
		encoder_data.veciloty_rpm=encoder_data.veciloty_rad*CONST_RAD_TO_RPM;
		TIM3_count=0;

	}
	LED1_OFF();
}
void TIM16_Handle()//200Hz
{
	Vofa_Packet(); // 生成并发送数据包
}

/**
 * @brief ADC1 电流采样完成回调函数
 *
 * 电流采样频率20khz
 *
 * @param hadc 传入的 ADC1
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{

    // 更新事件触发器
   // UNUSED(motor_data.components.current->hadc);
    // 检查完成转换的 ADC 是否为 ADC1
    if (hadc == &hadc2)
    {

        GetMotorADC1PhaseCurrent(&motor_data);
       // GetMotor_Angle(motor_data.components.encoder);
        MotorStateTask(&motor_data);

    }

}
