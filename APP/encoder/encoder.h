/*
 * encoder.h
 *
 *  Created on: Jun 18, 2025
 *      Author: arisery
 */

#ifndef ENCODER_ENCODER_H_
#define ENCODER_ENCODER_H_

#include "main.h"

// 常量定义
#define MOTOR_POLEPAIR 11
#define ENCODER_PLL_BANDWIDTH 2000.0f
#define ENCODER_CPR 32768//16384u     // 编码器分辨率u
#define ENCODER_CPR_F 16384.0f // 编码器分辨率f
#define ENCODER_CPR_DIV (ENCODER_CPR >> 1)
#define MAX_ANGLE 360.0f      // 360度为一圈
#define MAX_ANGLE_HALF 180.0f // 180度
#define RAW_ENCODER_TO_ANGLE (360.0f/ENCODER_CPR)
#define ELE_ENCODER_TO_ANGLE (11*RAW_ENCODER_TO_ANGLE)//0.24169922f
#define ELE_REVOLUTION_VALUE (ENCODER_CPR/11)

#define CONST_DEGREE_TO_RPM 1/60.0f
#define CONST_DEGREE_TO_RAD (2*PI/360.0f)
#define CONST_RAD_TO_RPM 60.0f/(2*PI)
#define CONST_RPM_TO_RAD (2*PI/60.0f)
// 方向枚举类型定义
typedef enum
{
    CW = 1,     // 顺时针方向
    CCW = -1,   // 逆时针方向
    UNKNOWN = 0 // 未知或无效状态
} Direction;

typedef struct
{
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *CS_Port;
    uint16_t CS_Pin;

    uint32_t angle;
    uint8_t rx_err_count;
    uint8_t check_err_count;

    int32_t offset_lut[128]; // 用于磁编码器线性化的查找表
    int32_t count;           // 磁编码器的当前计数值（在一个完整编码器周期内的计数值）

    // 角度信息
    uint8_t pole_pairs; // 电机极对数，用于计算电角度
    int cnt;

    int dir; // 磁编码器的旋转方向，+1 表示顺时针，-1 表示逆时针
    int pos_abs_;
    int count_in_cpr_;
    int count_in_cpr_prev;
    int shadow_count_; // 原始值累加计数（整数型）
    int EncoderInit_Flag;
    float pos_estimate_counts_; // 原始值累加计数（浮点型）
    float vel_estimate_counts_; // 原始值转速
    float pos_cpr_counts_;// 原始值（浮点型）
    float pos_estimate_;// 圈数
    float vel_estimate_;// 加速度rad/s
    float pos_cpr_;// 0-1
    float phase_;
    float interpolation_;
    int calib_valid; // (Auto)

    uint16_t encoder_offset; // offset// 设置编码器角度偏移量
    float speed;          // 速度
    float last_angle;     // 上一次的角度

    // 速度信息
    float theta_acc; // 电角度目标增量
    int raw; // 磁编码器的原始计数值
    float mec_angle,last_mec_angle;	//绝对机械角度
    float elec_angle_degree,elec_angle_rad;     // 电角度，对应于机械角度的电机转子位置（根据电机的极对数计算得到）
    int32_t round ;//圈数
    float veciloty_rpm;//转速 单位：转/分钟
    float veciloty_rad;//转速 单位 rad/s

} ENCODER_DATA;
/**
 * @brief 将角度归一化到 [0, 2π] 范围内
 *
 * 此函数将给定的角度值归一化到 [0, 2π] 范围内。
 *
 * @param angle 要归一化的角度
 */
float normalize_angle(float angle);


extern ENCODER_DATA encoder_data;
extern uint8_t angle[2];
extern uint16_t angle_abs;
#endif /* ENCODER_ENCODER_H_ */
