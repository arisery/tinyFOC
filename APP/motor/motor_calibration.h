#ifndef MOTOR_CALIBRATION_H
#define MOTOR_CALIBRATION_H

#include "FOCMotor.h"
#include "BLDCMotor.h"
#include "encoder.h"
#include "PID.h"

/**
 * @brief 校准结果状态码
 */
typedef enum
{
    CALIB_OK = 0,
    CALIB_FAILED,
    CALIB_IN_PROGRESS,
    CALIB_NOT_STARTED,
    CALIB_TIMEOUT,
    CALIB_OVERCURRENT,
} CALIB_STATUS;

/**
 * @brief 校准运行时上下文，保存各步骤的中间变量
 */
typedef struct
{
    // --- 电阻校准 (CS_MOTOR_R_*) ---
    float R_voltage;            // 施加的校准电压
    float R_current_sum;        // 电流累加
    uint32_t R_sample_count;    // 采样计数
    float R_measured;           // 测量得到的相电阻 Rs

    // --- 电感校准 (CS_MOTOR_L_*) ---
    float L_voltage;            // 施加的电压阶跃
    float L_sample_sum;         // L 采样值累加（每拍计算 L_i = (V - V_dead - Rs*i) / di_dt）
    uint32_t L_sample_count;    // 采样计数
    float L_i_prev;             // 上一拍电流（用于计算 di/dt）
    float L_measured;           // 测量得到的相电感 Ls
    uint8_t L_phase;            // 电感测量子阶段：0=锁定, 1=零电流, 2=采集di/dt, 3=稳态验证
    float L_i_steady;           // 稳态电流（用于交叉验证）

    // --- 高频注入法电感测量 (HFI) ---
    float hfi_voltage;          // 注入电压幅值 [V]
    float hfi_omega;            // 注入角频率 [rad/s]
    float hfi_sin_sum;          // i_d × sin(ωt) 累加（用于正交解调）
    float hfi_cos_sum;          // i_d × cos(ωt) 累加（用于同相解调）
    uint32_t hfi_sample_count;  // 采样计数
    float hfi_phase;            // 当前注入相位 [rad]
    uint8_t hfi_method;         // 电感测量方法选择：0=电压阶跃法, 1=高频注入法

    // --- 方向与极对数校准 (CS_DIR_PP_*) ---
    float dir_openloop_angle;   // 开环角度
    float dir_prev_angle;
    int32_t dir_encoder_start;  // 起始编码器值
    int32_t dir_encoder_end;    // 结束编码器值
    int32_t dir_encoder_delta;  // 编码器变化量
    int dir_measured;           // 检测到的方向 (+1/-1)
    uint32_t pp_elec_cycles;    // 检测到的电周期数
    uint32_t pp_measured;       // 检测到的极对数

    // --- 编码器偏移校准 (CS_ENCODER_*) ---
    float enc_openloop_angle;   // 开环旋转角度
    float enc_angle_start;
    int32_t enc_offset_sum;     // 偏移累加
    uint32_t enc_sample_count;  // 采样计数
    float enc_offset_measured;  // 测量得到的零位偏移
    int32_t enc_lut_index;      // LUT 构建当前索引
    float enc_lut_angle_step;   // LUT 角度步进

    // --- 通用 ---
    float V_dead;               // 死区压降 [V]（预计算，电阻/电感校准共用）
    uint32_t loop_counter;      // 当前步骤的循环计数
    uint32_t loop_target;       // 当前步骤的目标循环数
    CALIB_STATUS status;        // 校准整体状态
} CALIB_CONTEXT;

/**
 * @brief 启动电机校准流程
 * @param motor 指向电机数据结构
 * @return CALIB_STATUS
 */
CALIB_STATUS MotorCalib_Start(MOTOR_DATA *motor);

/**
 * @brief 校准状态机步进函数，需在控制环路中周期性调用
 * @param motor 指向电机数据结构
 * @return CALIB_STATUS 当前校准状态
 */
CALIB_STATUS MotorCalib_Step(MOTOR_DATA *motor);

/**
 * @brief 获取校准上下文（用于调试/上报）
 * @return 指向校准上下文的指针
 */
CALIB_CONTEXT *MotorCalib_GetContext(void);

/**
 * @brief 校准完成后的收尾：计算电流环增益、更新 FOC 参数
 * @param motor 指向电机数据结构
 */
void MotorCalib_ApplyResults(MOTOR_DATA *motor);

#endif // MOTOR_CALIBRATION_H
