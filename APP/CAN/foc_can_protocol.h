#ifndef FOC_CAN_PROTOCOL_H_
#define FOC_CAN_PROTOCOL_H_

#include <stdint.h>
#include "FOCMotor.h"

// ============================================================
// CAN ID 结构（标准帧 11-bit）
// ============================================================
// | 10  9  8 |   7  | 6  5  4  3  2  1  0 |
// |  设备ID  | 方向 |     指令索引          |
// ============================================================
// CAN_ID = (DeviceID << 8) | (Direction << 7) | CommandIndex

#define CAN_ID_DEVICE_SHIFT  8
#define CAN_ID_DIR_SHIFT     7
#define CAN_ID_CMD_SHIFT     0

#define CAN_DIR_HOST_TO_MOTOR   0
#define CAN_DIR_MOTOR_TO_HOST   1

// 设备ID范围: 0x01~0x07, 0x00=广播
#define CAN_DEVICE_ID_BROADCAST 0x00
#define CAN_DEVICE_ID_DEFAULT   0x01
#define CAN_DEVICE_ID_MAX       0x07

// ============================================================
// 指令索引定义（7-bit，0x00~0x7F）
// 方向=0（主机→电机）
// ============================================================
#define CAN_CMD_ENABLE_MOTOR    0x00  // 电机使能        → CAN_ID = 0x100/0x101/...
#define CAN_CMD_EMERGENCY_STOP  0x01  // 紧急停止        → CAN_ID = 0x101
#define CAN_CMD_SET_MODE        0x02  // 设置运行模式
#define CAN_CMD_SET_TORQUE      0x03  // 设置力矩目标
#define CAN_CMD_SET_SPEED       0x04  // 设置速度目标
#define CAN_CMD_SET_POSITION    0x05  // 设置位置目标
#define CAN_CMD_SET_MULTI       0x06  // 设置多目标
#define CAN_CMD_START_CALIB     0x07  // 启动校准
#define CAN_CMD_WRITE_PID_I     0x08  // 写电流环PID
#define CAN_CMD_WRITE_PID_V     0x09  // 写速度环PID
#define CAN_CMD_WRITE_PID_P     0x0A  // 写位置环PID
#define CAN_CMD_WRITE_I_MAX     0x0B  // 写电流限幅
#define CAN_CMD_WRITE_V_MAX     0x0C  // 写速度限幅
#define CAN_CMD_WRITE_PP        0x0D  // 写极对数
#define CAN_CMD_SAVE_FLASH      0x0E  // 参数保存到Flash
#define CAN_CMD_READ_PARAM      0x0F  // 读取参数请求

// 方向=1（电机→主机）
#define CAN_CMD_RESP_PID_I      0x00  // 电流环参数回传  → CAN_ID = 0x180
#define CAN_CMD_RESP_PID_V      0x01  // 速度环参数回传
#define CAN_CMD_RESP_PID_P      0x02  // 位置环参数回传
#define CAN_CMD_RESP_CALIB      0x03  // 校准结果回传
#define CAN_CMD_STATUS_1        0x04  // 电机状态1
#define CAN_CMD_STATUS_2        0x05  // 电机状态2
#define CAN_CMD_STATUS_ENCODER  0x06  // 编码器状态
#define CAN_CMD_RAW_FORWARD     0x07  // 原始CAN转发
#define CAN_CMD_HEARTBEAT       0x08  // 心跳

// ============================================================
// 校准项目掩码
// ============================================================
#define CAN_CALIB_MASK_R        0x01
#define CAN_CALIB_MASK_L        0x02
#define CAN_CALIB_MASK_PP       0x04
#define CAN_CALIB_MASK_ALL      0x07

// ============================================================
// 运行模式
// ============================================================
#define CAN_MODE_TORQUE         0
#define CAN_MODE_VELOCITY       1
#define CAN_MODE_POSITION       2
#define CAN_MODE_OPENLOOP       3

// ============================================================
// 故障码位域
// ============================================================
#define CAN_FAULT_NONE          0x0000
#define CAN_FAULT_OVERCURRENT   0x0001
#define CAN_FAULT_OVERVOLTAGE   0x0002
#define CAN_FAULT_UNDERVOLTAGE  0x0004
#define CAN_FAULT_OVERTEMP      0x0008
#define CAN_FAULT_ENCODER       0x0010
#define CAN_FAULT_TIMEOUT       0x0020
#define CAN_FAULT_HARDWARE      0x0040

// ============================================================
// 状态字位定义
// ============================================================
#define CAN_STATUS_BIT_ENABLED      (1 << 0)
#define CAN_STATUS_BIT_RUNNING      (1 << 1)
#define CAN_STATUS_BIT_MODE_SHIFT   2
#define CAN_STATUS_BIT_MODE_MASK    0x03
#define CAN_STATUS_BIT_FAULT        (1 << 4)
#define CAN_STATUS_BIT_CALIBRATED   (1 << 5)

// ============================================================
// 公共接口
// ============================================================

/**
 * @brief 初始化 CAN 协议处理层
 * @param motor 电机数据结构体指针
 * @param device_id 本机 CAN 设备地址（0x01~0x07）
 */
void FOC_CAN_Init(MOTOR_DATA *motor, uint8_t device_id);

/**
 * @brief 解析并处理接收到的 CAN 帧（标准帧，11-bit ID）
 * @param rx_id 接收到的 CAN ID
 * @param rx_data 接收到的数据（8字节）
 * @param len 数据长度
 */
void FOC_CAN_ParseRxFrame(uint32_t rx_id, uint8_t rx_data[8], uint8_t len);

/**
 * @brief 发送校准结果帧
 * @param status 校准状态（0=校准中, 1=成功, 2=失败）
 * @param mask 已校准项目掩码
 */
void FOC_CAN_SendCalibResult(uint8_t status, uint8_t mask);

/**
 * @brief 发送状态帧1（力矩/速度/位置/温度）
 */
void FOC_CAN_SendStatus1(void);

/**
 * @brief 发送状态帧2（Id/Iq/母线电压/故障码）
 */
void FOC_CAN_SendStatus2(void);

/**
 * @brief 发送编码器状态帧
 */
void FOC_CAN_SendEncoderStatus(void);

/**
 * @brief 发送心跳帧
 */
void FOC_CAN_SendHeartbeat(void);

/**
 * @brief 发送参数回传帧
 * @param cmd_index 回传指令索引
 */
void FOC_CAN_SendParamResponse(uint8_t cmd_index);

/**
 * @brief 周期性状态上报任务
 */
void FOC_CAN_StatusTask(void);

/**
 * @brief 设置本机 CAN 设备地址
 * @param id 设备地址（0x01~0x07，0x00=广播）
 */
void FOC_CAN_SetDeviceID(uint8_t id);

/**
 * @brief 获取本机 CAN 设备地址
 * @return 设备地址
 */
uint8_t FOC_CAN_GetDeviceID(void);

#endif /* FOC_CAN_PROTOCOL_H_ */
