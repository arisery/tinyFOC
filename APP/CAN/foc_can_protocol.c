#include "foc_can_protocol.h"
#include "motor_calibration.h"
#include "stm32g4xx_hal_fdcan.h"
#include <string.h>
#include <math.h>

extern FDCAN_HandleTypeDef hfdcan1;

// ============================================================
// 内部变量
// ============================================================
static MOTOR_DATA *can_motor = NULL;
static uint8_t can_device_id = CAN_DEVICE_ID_DEFAULT;

// 发送缓冲区
static uint8_t tx_buffer[8];
static FDCAN_TxHeaderTypeDef tx_header;

// ============================================================
// CAN ID 构建与解析（标准帧 11-bit）
// ============================================================

static uint32_t BuildCanID(uint8_t device_id, uint8_t direction, uint8_t cmd_index)
{
    return ((uint32_t)(device_id & 0x07) << CAN_ID_DEVICE_SHIFT)
         | ((uint32_t)(direction & 0x01) << CAN_ID_DIR_SHIFT)
         | ((uint32_t)(cmd_index & 0x7F) << CAN_ID_CMD_SHIFT);
}

static int CAN_SendFrame(uint32_t can_id, uint8_t *data, uint8_t len)
{
    tx_header.Identifier = can_id;
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = (len <= 8) ? (uint32_t)len : FDCAN_DLC_BYTES_8;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0x00;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, data);
}

// ============================================================
// 小端字节序转换
// ============================================================

static void WriteInt16(uint8_t *buf, int16_t val)
{
    buf[0] = (uint8_t)(val & 0xFF);
    buf[1] = (uint8_t)((val >> 8) & 0xFF);
}

static void WriteInt32(uint8_t *buf, int32_t val)
{
    buf[0] = (uint8_t)(val & 0xFF);
    buf[1] = (uint8_t)((val >> 8) & 0xFF);
    buf[2] = (uint8_t)((val >> 16) & 0xFF);
    buf[3] = (uint8_t)((val >> 24) & 0xFF);
}

static void WriteUInt16(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)(val & 0xFF);
    buf[1] = (uint8_t)((val >> 8) & 0xFF);
}

static void WriteUInt32(uint8_t *buf, uint32_t val)
{
    buf[0] = (uint8_t)(val & 0xFF);
    buf[1] = (uint8_t)((val >> 8) & 0xFF);
    buf[2] = (uint8_t)((val >> 16) & 0xFF);
    buf[3] = (uint8_t)((val >> 24) & 0xFF);
}

static int16_t ReadInt16(const uint8_t *buf)
{
    return (int16_t)(buf[0] | (buf[1] << 8));
}

static int32_t ReadInt32(const uint8_t *buf)
{
    return (int32_t)(buf[0] | (buf[1] << 8) | (buf[2] << 16) | (buf[3] << 24));
}

static uint16_t ReadUInt16(const uint8_t *buf)
{
    return (uint16_t)(buf[0] | (buf[1] << 8));
}

// ============================================================
// 控制帧处理（方向=0）
// ============================================================

static void HandleControlFrame(uint8_t cmd_index, uint8_t data[8])
{
    FOC_DATA *foc = can_motor->components.foc;
    if (foc == NULL)
        return;

    switch (cmd_index)
    {
    case CAN_CMD_ENABLE_MOTOR:
        if (data[0] == 0x01)
        {
            can_motor->state.State_Mode = STATE_MODE_RUNNING;
            can_motor->state.Main_Mode = MODE_RUNNING;
        }
        else
        {
            can_motor->state.State_Mode = STATE_MODE_IDLE;
            can_motor->state.Main_Mode = MODE_IDLE;
            FOC_voltage(foc, 0.0f, 0.0f, 0.0f);
        }
        break;

    case CAN_CMD_EMERGENCY_STOP:
        can_motor->state.State_Mode = STATE_MODE_IDLE;
        can_motor->state.Sub_State = SUB_STATE_IDLE;
        can_motor->state.Main_Mode = MODE_IDLE;
        FOC_voltage(foc, 0.0f, 0.0f, 0.0f);
        break;

    case CAN_CMD_SET_MODE:
        switch (data[0])
        {
        case CAN_MODE_TORQUE:
            can_motor->state.Control_Mode = CONTROL_MODE_TORQUE;
            can_motor->state.Running_Mode = FOC_CURRENT;
            break;
        case CAN_MODE_VELOCITY:
            can_motor->state.Control_Mode = CONTROL_MODE_VELOCITY;
            can_motor->state.Running_Mode = FOC_VECILOTY;
            break;
        case CAN_MODE_POSITION:
            can_motor->state.Control_Mode = CONTROL_MODE_POSITION;
            can_motor->state.Running_Mode = FOC_POSITION;
            break;
        case CAN_MODE_OPENLOOP:
            can_motor->state.Control_Mode = CONTROL_MODE_OPEN;
            can_motor->state.Running_Mode = FOC_OPENLOOP;
            break;
        }
        break;

    case CAN_CMD_SET_TORQUE:
        if (can_motor->state.Control_Mode == CONTROL_MODE_TORQUE)
        {
            // 力矩值：int16, 0.01N·m/LSB
            float torque_target = ReadInt16(data) * 0.01f;
            // 转换为电流目标：iq = torque / KT
            // 防止除零：若 MOTOR_TORQUE_CONST 为 0，直接用力矩值作为电流目标
            if (MOTOR_TORQUE_CONST > 0.0f)
                foc->iq_set = torque_target / MOTOR_TORQUE_CONST;
            else
                foc->iq_set = torque_target;  // 无力矩常数时，直接作为电流目标
        }
        break;

    case CAN_CMD_SET_SPEED:
        if (can_motor->state.Control_Mode == CONTROL_MODE_VELOCITY)
        {
            float speed_target = (float)ReadInt32(data);
            // 速度目标存储：复用 input_position 作为通用目标值寄存
            // 在速度模式下，control_tick() 或上层逻辑应读取此值作为速度目标
            can_motor->input_position = speed_target;
        }
        break;

    case CAN_CMD_SET_POSITION:
        if (can_motor->state.Control_Mode == CONTROL_MODE_POSITION)
        {
            float pos_target = ReadInt32(data) * 0.01f;
            can_motor->input_position = pos_target;
        }
        break;

    case CAN_CMD_SET_MULTI:
        {
            uint8_t mode = data[0];
            float torque = ReadInt16(&data[1]) * 0.01f;
            float speed = ReadInt16(&data[3]) * 0.1f;
            float position = ReadInt16(&data[5]) * 0.1f;

            switch (mode)
            {
            case CAN_MODE_TORQUE:
                can_motor->state.Control_Mode = CONTROL_MODE_TORQUE;
                can_motor->state.Running_Mode = FOC_CURRENT;
                foc->iq_set = torque;
                break;
            case CAN_MODE_VELOCITY:
                can_motor->state.Control_Mode = CONTROL_MODE_VELOCITY;
                can_motor->state.Running_Mode = FOC_VECILOTY;
                can_motor->input_position = speed;
                break;
            case CAN_MODE_POSITION:
                can_motor->state.Control_Mode = CONTROL_MODE_POSITION;
                can_motor->state.Running_Mode = FOC_POSITION;
                can_motor->input_position = position;
                break;
            case CAN_MODE_OPENLOOP:
                can_motor->state.Control_Mode = CONTROL_MODE_OPEN;
                can_motor->state.Running_Mode = FOC_OPENLOOP;
                foc->iq_set = torque;  // 开环模式下力矩目标作为电流目标
                break;
            default:
                break;
            }
        }
        break;

    case CAN_CMD_START_CALIB:
        if (data[0] & CAN_CALIB_MASK_ALL)
        {
            MotorCalib_Start(can_motor);
        }
        break;

    default:
        break;
    }
}

// ============================================================
// 参数帧处理（方向=0）
// ============================================================

static void HandleParamFrame(uint8_t cmd_index, uint8_t data[8])
{
    FOC_DATA *foc = can_motor->components.foc;
    if (foc == NULL)
        return;

    switch (cmd_index)
    {
    case CAN_CMD_WRITE_PID_I:
        {
            uint16_t kp = ReadUInt16(&data[0]);
            uint16_t ki = ReadUInt16(&data[2]);
            foc->current_ctrl_p_gain = kp * 0.001f;
            foc->current_ctrl_i_gain = ki * 0.001f;
        }
        break;

    case CAN_CMD_WRITE_PID_V:
        {
            PID_t *pid = can_motor->VelPID;
            if (pid != NULL)
            {
                pid->Kp = ReadUInt16(&data[0]) * 0.001f;
                pid->Ki = ReadUInt16(&data[2]) * 0.001f;
                pid->Kd = ReadUInt16(&data[4]) * 0.001f;
            }
        }
        break;

    case CAN_CMD_WRITE_PID_P:
        {
            PID_t *pid = can_motor->PosPID;
            if (pid != NULL)
            {
                pid->Kp = ReadUInt16(&data[0]) * 0.001f;
                pid->Ki = ReadUInt16(&data[2]) * 0.001f;
                pid->Kd = ReadUInt16(&data[4]) * 0.001f;
            }
        }
        break;

    case CAN_CMD_WRITE_I_MAX:
        // 电流限幅：uint16, 0.01A/LSB
        // 预留接口
        break;

    case CAN_CMD_WRITE_V_MAX:
        // 速度限幅：uint16, 1rpm/LSB
        break;

    case CAN_CMD_WRITE_PP:
        can_motor->components.encoder->pole_pairs = data[0];
        break;

    case CAN_CMD_SAVE_FLASH:
        if (data[0] == 0xA5)
        {
            // Flash_SaveParams();
        }
        break;

    case CAN_CMD_READ_PARAM:
        {
            uint8_t group = data[0];
            switch (group)
            {
            case 0: FOC_CAN_SendParamResponse(CAN_CMD_RESP_PID_I); break;
            case 1: FOC_CAN_SendParamResponse(CAN_CMD_RESP_PID_V); break;
            case 2: FOC_CAN_SendParamResponse(CAN_CMD_RESP_PID_P); break;
            case 3: /* 限幅参数回传 - 预留，需添加限幅回传指令索引 */
                {
                    // 组号3=限幅：回传电流限幅和速度限幅
                    // 当前协议未定义限幅回传指令，使用原始CAN转发或自定义
                    // 临时：不响应或可通过调试帧回传
                }
                break;
            case 4: /* 电机参数回传 - 预留 */
                {
                    // 组号4=电机参数：回传极对数、Rs、Ls 等
                    // 临时：发送校准结果帧（状态=1成功，但只有极对数有效）
                    FOC_CAN_SendCalibResult(1, CAN_CALIB_MASK_PP);
                }
                break;
            default: break;
            }
        }
        break;

    default:
        break;
    }
}

// ============================================================
// 公共接口实现
// ============================================================

void FOC_CAN_Init(MOTOR_DATA *motor, uint8_t device_id)
{
    can_motor = motor;
    // 限制设备ID范围 0x01~0x07
    can_device_id = (device_id > 0 && device_id <= CAN_DEVICE_ID_MAX) ? device_id : CAN_DEVICE_ID_DEFAULT;
    memset(&tx_header, 0, sizeof(tx_header));
}

void FOC_CAN_ParseRxFrame(uint32_t rx_id, uint8_t rx_data[8], uint8_t len)
{
    if (can_motor == NULL)
        return;

    // 解析标准帧 CAN ID
    uint8_t device_id  = (uint8_t)((rx_id >> CAN_ID_DEVICE_SHIFT) & 0x07);
    uint8_t direction  = (uint8_t)((rx_id >> CAN_ID_DIR_SHIFT) & 0x01);
    uint8_t cmd_index  = (uint8_t)((rx_id >> CAN_ID_CMD_SHIFT) & 0x7F);

    // 检查设备ID：广播地址(0)或本机地址
    if (device_id != CAN_DEVICE_ID_BROADCAST && device_id != can_device_id)
        return;

    // 只处理主机→电机的帧
    if (direction != CAN_DIR_HOST_TO_MOTOR)
        return;

    // 根据指令索引范围分发
    if (cmd_index <= 0x0F)
    {
        // 索引 0x00~0x0F → 控制帧
        HandleControlFrame(cmd_index, rx_data);
    }
    else
    {
        if (len < 1 || len > 8)
            return;
        HandleParamFrame(cmd_index, rx_data);
    }
}

void FOC_CAN_SendCalibResult(uint8_t status, uint8_t mask)
{
    if (can_motor == NULL)
        return;

    CALIB_CONTEXT *ctx = MotorCalib_GetContext();
    if (ctx == NULL)
        return;

    uint32_t can_id = BuildCanID(can_device_id, CAN_DIR_MOTOR_TO_HOST, CAN_CMD_RESP_CALIB);

    tx_buffer[0] = status;
    tx_buffer[1] = mask;
    // 相电阻：uint16, 0.001Ω/LSB
    float r_val = ctx->R_measured * 1000.0f;
    if (r_val > 65535.0f) r_val = 65535.0f;
    WriteUInt16(&tx_buffer[2], (uint16_t)r_val);
    // 相电感：uint16, 0.001mH/LSB
    float l_val = ctx->L_measured * 1000000.0f;
    if (l_val > 65535.0f) l_val = 65535.0f;
    WriteUInt16(&tx_buffer[4], (uint16_t)l_val);
    tx_buffer[6] = (uint8_t)ctx->pp_measured;
    tx_buffer[7] = 0x00;

    CAN_SendFrame(can_id, tx_buffer, 8);
}

void FOC_CAN_SendStatus1(void)
{
    if (can_motor == NULL)
        return;

    FOC_DATA *foc = can_motor->components.foc;
    ENCODER_DATA *enc = can_motor->components.encoder;
    if (foc == NULL || enc == NULL)
        return;

    uint32_t can_id = BuildCanID(can_device_id, CAN_DIR_MOTOR_TO_HOST, CAN_CMD_STATUS_1);

    // 状态字
    uint8_t status_word = 0;
    if (can_motor->state.State_Mode == STATE_MODE_RUNNING)
        status_word |= CAN_STATUS_BIT_ENABLED;
    if (can_motor->state.Main_Mode == MODE_RUNNING)
        status_word |= CAN_STATUS_BIT_RUNNING;
    // 运行模式编码：文档要求 bit2-3 = 00=力矩, 01=速度, 10=位置, 11=开环
    // 但 CONTROL_MODE 枚举值：0=开环, 1=力矩, 2=速度, 3=位置
    // 需要映射转换
    uint8_t mode_bits;
    switch (can_motor->state.Control_Mode)
    {
    case CONTROL_MODE_TORQUE:     mode_bits = 0x00; break;  // 00 = 力矩
    case CONTROL_MODE_VELOCITY:   mode_bits = 0x01; break;  // 01 = 速度
    case CONTROL_MODE_POSITION:   mode_bits = 0x02; break;  // 10 = 位置
    case CONTROL_MODE_OPEN:       mode_bits = 0x03; break;  // 11 = 开环
    default:                      mode_bits = 0x03; break;  // 默认开环
    }
    status_word |= (mode_bits << CAN_STATUS_BIT_MODE_SHIFT);
    if (can_motor->state.Fault_State != FAULT_STATE_NORMAL)
        status_word |= CAN_STATUS_BIT_FAULT;
    if (enc->calib_valid)
        status_word |= CAN_STATUS_BIT_CALIBRATED;

    tx_buffer[0] = status_word;
    float torque_val = foc->i_q * MOTOR_TORQUE_CONST * 100.0f;
    if (torque_val > 32767.0f) torque_val = 32767.0f;
    if (torque_val < -32768.0f) torque_val = -32768.0f;
    WriteInt16(&tx_buffer[1], (int16_t)torque_val);
    float speed_val = enc->veciloty_rpm * 10.0f;
    if (speed_val > 32767.0f) speed_val = 32767.0f;
    if (speed_val < -32768.0f) speed_val = -32768.0f;
    WriteInt16(&tx_buffer[3], (int16_t)speed_val);
    float pos_val = enc->mec_angle * 10.0f;
    if (pos_val > 32767.0f) pos_val = 32767.0f;
    if (pos_val < -32768.0f) pos_val = -32768.0f;
    WriteInt16(&tx_buffer[5], (int16_t)pos_val);
    tx_buffer[7] = (uint8_t)foc->Chip_Temperature;

    CAN_SendFrame(can_id, tx_buffer, 8);
}

void FOC_CAN_SendStatus2(void)
{
    if (can_motor == NULL)
        return;

    FOC_DATA *foc = can_motor->components.foc;
    if (foc == NULL)
        return;

    uint32_t can_id = BuildCanID(can_device_id, CAN_DIR_MOTOR_TO_HOST, CAN_CMD_STATUS_2);

    float id_val = foc->i_d * 100.0f;
    if (id_val > 32767.0f) id_val = 32767.0f;
    if (id_val < -32768.0f) id_val = -32768.0f;
    WriteInt16(&tx_buffer[0], (int16_t)id_val);
    float iq_val = foc->i_q * 100.0f;
    if (iq_val > 32767.0f) iq_val = 32767.0f;
    if (iq_val < -32768.0f) iq_val = -32768.0f;
    WriteInt16(&tx_buffer[2], (int16_t)iq_val);
    float vbus_val = foc->vbus * 100.0f;
    if (vbus_val > 65535.0f) vbus_val = 65535.0f;
    WriteUInt16(&tx_buffer[4], (uint16_t)vbus_val);

    uint16_t fault_code = CAN_FAULT_NONE;
    if (can_motor->state.Fault_State == FAULT_STATE_OVER_CURRENT)
        fault_code |= CAN_FAULT_OVERCURRENT;
    else if (can_motor->state.Fault_State == FAULT_STATE_OVER_VOLTAGE)
        fault_code |= CAN_FAULT_OVERVOLTAGE;
    else if (can_motor->state.Fault_State == FAULT_STATE_UNDER_VOLTAGE)
        fault_code |= CAN_FAULT_UNDERVOLTAGE;
    else if (can_motor->state.Fault_State == FAULT_STATE_OVER_TEMPERATURE)
        fault_code |= CAN_FAULT_OVERTEMP;
    WriteUInt16(&tx_buffer[6], fault_code);

    CAN_SendFrame(can_id, tx_buffer, 8);
}

void FOC_CAN_SendEncoderStatus(void)
{
    if (can_motor == NULL)
        return;

    ENCODER_DATA *enc = can_motor->components.encoder;
    if (enc == NULL)
        return;

    uint32_t can_id = BuildCanID(can_device_id, CAN_DIR_MOTOR_TO_HOST, CAN_CMD_STATUS_ENCODER);

    WriteUInt16(&tx_buffer[0], (uint16_t)(enc->mec_angle * 100.0f));
    WriteUInt16(&tx_buffer[2], (uint16_t)(enc->elec_angle_degree * 100.0f));
    WriteUInt32(&tx_buffer[4], (uint32_t)enc->raw);

    CAN_SendFrame(can_id, tx_buffer, 8);
}

void FOC_CAN_SendHeartbeat(void)
{
    uint32_t can_id = BuildCanID(can_device_id, CAN_DIR_MOTOR_TO_HOST, CAN_CMD_HEARTBEAT);

    tx_buffer[0] = 0x01;
    tx_buffer[1] = can_device_id;
    memset(&tx_buffer[2], 0, 6);

    CAN_SendFrame(can_id, tx_buffer, 8);
}

void FOC_CAN_SendParamResponse(uint8_t cmd_index)
{
    if (can_motor == NULL)
        return;

    FOC_DATA *foc = can_motor->components.foc;
    if (foc == NULL)
        return;

    uint32_t can_id = BuildCanID(can_device_id, CAN_DIR_MOTOR_TO_HOST, cmd_index);

    memset(tx_buffer, 0, 8);

    switch (cmd_index)
    {
    case CAN_CMD_RESP_PID_I:
        {
            float kp_val = foc->current_ctrl_p_gain * 1000.0f;
            float ki_val = foc->current_ctrl_i_gain * 1000.0f;
            if (kp_val > 65535.0f) kp_val = 65535.0f;
            if (ki_val > 65535.0f) ki_val = 65535.0f;
            WriteUInt16(&tx_buffer[0], (uint16_t)kp_val);
            WriteUInt16(&tx_buffer[2], (uint16_t)ki_val);
        }
        break;

    case CAN_CMD_RESP_PID_V:
        {
            PID_t *pid = can_motor->VelPID;
            if (pid != NULL)
            {
                float kp_val = pid->Kp * 1000.0f;
                float ki_val = pid->Ki * 1000.0f;
                float kd_val = pid->Kd * 1000.0f;
                if (kp_val > 65535.0f) kp_val = 65535.0f;
                if (ki_val > 65535.0f) ki_val = 65535.0f;
                if (kd_val > 65535.0f) kd_val = 65535.0f;
                WriteUInt16(&tx_buffer[0], (uint16_t)kp_val);
                WriteUInt16(&tx_buffer[2], (uint16_t)ki_val);
                WriteUInt16(&tx_buffer[4], (uint16_t)kd_val);
            }
        }
        break;

    case CAN_CMD_RESP_PID_P:
        {
            PID_t *pid = can_motor->PosPID;
            if (pid != NULL)
            {
                float kp_val = pid->Kp * 1000.0f;
                float ki_val = pid->Ki * 1000.0f;
                float kd_val = pid->Kd * 1000.0f;
                if (kp_val > 65535.0f) kp_val = 65535.0f;
                if (ki_val > 65535.0f) ki_val = 65535.0f;
                if (kd_val > 65535.0f) kd_val = 65535.0f;
                WriteUInt16(&tx_buffer[0], (uint16_t)kp_val);
                WriteUInt16(&tx_buffer[2], (uint16_t)ki_val);
                WriteUInt16(&tx_buffer[4], (uint16_t)kd_val);
            }
        }
        break;

    default:
        return;
    }

    CAN_SendFrame(can_id, tx_buffer, 8);
}

void FOC_CAN_StatusTask(void)
{
    if (can_motor == NULL)
        return;

    FOC_CAN_SendStatus1();
    FOC_CAN_SendStatus2();
    FOC_CAN_SendEncoderStatus();
}

void FOC_CAN_SetDeviceID(uint8_t id)
{
    can_device_id = (id > 0 && id <= CAN_DEVICE_ID_MAX) ? id : CAN_DEVICE_ID_DEFAULT;
}

uint8_t FOC_CAN_GetDeviceID(void)
{
    return can_device_id;
}
