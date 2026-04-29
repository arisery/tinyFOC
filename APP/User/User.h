/*
 * User.h
 *
 *  Created on: May 23, 2025
 *      Author: arisery
 */

#ifndef USER_USER_H_
#define USER_USER_H_
#include "main.h"
//#include "stm32g431xx.h"

#define LED1_Pin GPIO_PIN_11
#define LED1_GPIO_Port GPIOB
#define LED1_ON() HAL_GPIO_WritePin(LED1_GPIO_Port,LED1_Pin,GPIO_PIN_SET);
#define LED1_OFF() HAL_GPIO_WritePin(LED1_GPIO_Port,LED1_Pin,GPIO_PIN_RESET);
#define LED1_TOGGLE() HAL_GPIO_TogglePin(LED1_GPIO_Port,LED1_Pin);

#define LED2_Pin GPIO_PIN_12
#define LED2_GPIO_Port GPIOB
#define LED2_ON() HAL_GPIO_WritePin(LED2_GPIO_Port,LED2_Pin,GPIO_PIN_SET);
#define LED2_OFF() HAL_GPIO_WritePin(LED2_GPIO_Port,LED2_Pin,GPIO_PIN_RESET);
#define LED2_TOGGLE() HAL_GPIO_TogglePin(LED2_GPIO_Port,LED2_Pin);


typedef struct
{
    /*--------------------------------------------------
     * 1. PID 控制器（电流环、电角速度环、位置环）
     *--------------------------------------------------*/
//	PID_t pid_id, pid_iq, pid_speed, pid_position;

    /*--------------------------------------------------
     * 2. 遥控器输入（目标量）
     *--------------------------------------------------*/
	struct Remote_Control
	{
		float target_speed;
		float target_position;
		float target_torque;
		float dead_zone;
		uint8_t enable;
	} rc;

    /*--------------------------------------------------
     * 3. 电机自身参数
     *--------------------------------------------------*/
    struct Motor_Param
    {
        float pole_pairs;          // 极对数
        float Rs;                  // 定子电阻
        float Ld;                  // D 轴电感
        float Lq;                  // Q 轴电感
        float flux_linkage;        // 反电势磁链
        float max_current;         // 最大电流
        float max_speed;           // 最大电角速度
        float rated_voltage;
    } motor;

    /*--------------------------------------------------
     * 4. 编码器、角度与速度估计
     *--------------------------------------------------*/
    struct Encoder
    {
        int32_t raw_count;
        float angle_elec;          // 电角度
        float angle_mech;          // 机械角度
        float speed_elec;          // 电角速度
        float speed_mech;          // 机械速度
        float offset;              // 零位校准
        int32_t cpr;               // 线数（counts per revolution）
    } encoder;

    /*--------------------------------------------------
     * 5. 观测器（SMO/Luenberger/PLL）可选
     *--------------------------------------------------*/
    struct Observer
    {
        float est_angle_elec;
        float est_speed_elec;
        float bemf_alpha;
        float bemf_beta;
        float gain;
    } observer;

    /*--------------------------------------------------
     * 6. SVPWM / Clarke / Park 变换
     *--------------------------------------------------*/
    struct FOC_Transform
    {
        float ia, ib, ic;          // 三相电流
        float i_alpha, i_beta;     // Clarke
        float id, iq;              // Park
        float v_alpha, v_beta;     // 反变换
        float vd, vq;
        float duty_a, duty_b, duty_c;
    } foc;

    /*--------------------------------------------------
     * 7. 限幅器设计（通用）
     *--------------------------------------------------*/
    struct Limiters
    {
        float id_max;
        float iq_max;
        float speed_max;
        float voltage_max;
        float current_filter_coeff;  // 低通滤波系数
    } limit;

    /*--------------------------------------------------
     * 8. 电流采样信息
     *--------------------------------------------------*/
    struct Current_Sample
    {
        float ia_raw;
        float ib_raw;
        float ic_raw;
        float offset_a;
        float offset_b;
        float offset_c;
        float filter_coeff;
    } current;

    /*--------------------------------------------------
     * 9. FOC 运行状态变量
     *--------------------------------------------------*/
    struct FOC_State
    {
        uint8_t enable;
        uint8_t open_loop;         // 开环模式 eg. 角度扭动
        float open_loop_angle;
        float bus_voltage;
        float temperature;
        uint32_t timestamp;
    } state;

} FOC_Driver;

void TIM3_Handle();
void TIM16_Handle();


#endif /* USER_USER_H_ */
