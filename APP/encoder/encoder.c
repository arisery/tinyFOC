/*
 * encoder.c
 *
 *  Created on: Jun 18, 2025
 *      Author: arisery
 */


#include "encoder.h"

#include "FOCMotor.h"
#define SPI1_CS_GPIO_Port 0
#define SPI1_CS_Pin 0

uint8_t angle[2];
uint16_t angle_abs;
ENCODER_DATA encoder_data = {
    .hspi                 = NULL, // 指向 SPI 外设的指针
    .CS_Port              = SPI1_CS_GPIO_Port,    // 片选引脚的端口
    .CS_Pin               = SPI1_CS_Pin,          // 片选引脚的引脚号
    .pole_pairs           = MPTOR_P,              // 设置极对数为电机参数
    .encoder_offset       = MOTOR_OFFSET,         // 设置电角度偏移量
    .dir                  = MOTOR_DIRECTION,      // 设置编码器旋转方向为顺时针
    .raw                  = 0,                    // 初始化原始计数值为0
    .cnt                  = 0,                    // 计数器
    .theta_acc            = 0.01f,                // 设置角度累加步长为0.01弧度
    .count_in_cpr_        = 0,                    // 原始值（整数型）
    .shadow_count_        = 0,                    // 原始值累加计数（整数型）
    .pos_estimate_counts_ = 0.0f,                 // 原始值累加计数（浮点型）
    .vel_estimate_counts_ = 0.0f,                 // 原始值转速
    .pos_cpr_counts_      = 0.0f,                 // 原始值（浮点型）
    .pos_estimate_        = 0.0f,                 // 估计位置
    .vel_estimate_        = 0.0f,                 // 估计速度
    .pos_cpr_             = 0.0f,                 // 0-1
    .phase_               = 0.0f,                 // 电角度
    .interpolation_       = 0.0f,                 // 插值系数
		.elec_angle_degree = 0.0f,                 // 电角度
		.elec_angle_rad = 0,
    .mec_angle            = 0.0f,                 // 机械角度
    .calib_valid          = false,                // 表示校准的数据是否有效
};
/**
 * @brief 将角度归一化到 [0, 2π] 范围内
 *
 * 此函数将给定的角度值归一化到 [0, 2π] 范围内。
 *
 * @param angle 要归一化的角度
 */
float normalize_angle(float angle)
{
    float a = fmod(angle, M_2PI);    // 使用取余运算进行归一化
    return a >= 0 ? a : (a + M_2PI); // 确保返回值在 [0, 2π] 范围内
}
