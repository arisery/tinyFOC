#include "bsp_can.h"
#include "stm32g4xx_hal.h"
#include "stm32g4xx_hal_fdcan.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

FDCAN_FilterTypeDef FDCAN_Filter;
FDCAN_TxHeaderTypeDef CAN_TXHeader;
FDCAN_RxHeaderTypeDef CAN_RXHeader;

uint8_t CANTX[8] = { 0x99, 0x88, 0x77, 0x66, 0x55, 0x44, 0x66, 0x77 };
uint8_t CANRX[8] = { 0 };

#define CAN_PID_MAP_MAX_NUM 20U

static CAN_PID_Map_t can_pid_map[CAN_PID_MAP_MAX_NUM];
static uint8_t can_pid_map_num = 0U;
static volatile uint8_t can_pid_update_flag = 0U;
static volatile uint8_t can_pid_update_index = 0U;
static volatile float can_pid_update_value = 0.0f;

static float BSP_CAN_BytesToFloat(const uint8_t data[4])
{
    float value = 0.0f;
    memcpy(&value, data, sizeof(value));
    return value;
}

static void BSP_CAN_WritePidParam(CAN_PID_Map_t *map, float value)
{
    if ((map == NULL) || (map->pid == NULL))
    {
        return;
    }

    switch (map->param_type)
    {
    case CAN_PID_PARAM_KP:
        map->pid->Kp = value;
        if (map->param_cache != NULL)
        {
            *map->param_cache = value;
        }
        break;

    case CAN_PID_PARAM_KI:
        map->pid->Ki = value;
        if (map->param_cache != NULL)
        {
            *map->param_cache = value;
        }
        break;

    case CAN_PID_PARAM_KD:
        map->pid->Kd = value;
        if (map->param_cache != NULL)
        {
            *map->param_cache = value;
        }
        break;

    case CAN_PID_PARAM_MAX_OUT:
        map->pid->max_out = value;
        break;

    case CAN_PID_PARAM_MAX_IOUT:
        map->pid->max_iout = value;
        break;

    default:
        return;
    }

    if (map->clear_after_update != 0U)
    {
        PID_clear(map->pid);
    }
}

static void BSP_CAN_HandleRxMessage(FDCAN_RxHeaderTypeDef *rx_header, uint8_t rx_data[8])
{
    uint8_t index = 0U;

    if ((rx_header == NULL) || (rx_data == NULL))
    {
        return;
    }

    if (rx_header->IdType != FDCAN_STANDARD_ID)
    {
        return;
    }

    for (index = 0U; index < can_pid_map_num; index++)
    {
        if (can_pid_map[index].rx_id == rx_header->Identifier)
        {
            float value = BSP_CAN_BytesToFloat(rx_data);
            BSP_CAN_WritePidParam(&can_pid_map[index], value);
            can_pid_update_index = index;
            can_pid_update_value = value;
            can_pid_update_flag = 1U;
            break;
        }
    }
}

void BSP_CAN_init(void)
{
    FDCAN_Filter.IdType = FDCAN_STANDARD_ID;
    FDCAN_Filter.FilterIndex = 0;
    FDCAN_Filter.FilterType = FDCAN_FILTER_RANGE;
    FDCAN_Filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    FDCAN_Filter.FilterID1 = 0;
    FDCAN_Filter.FilterID2 = 0x7FF;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN_Filter);

    CAN_TXHeader.IdType = FDCAN_STANDARD_ID;
    CAN_TXHeader.Identifier = 0xCE;
    CAN_TXHeader.DataLength = FDCAN_DLC_BYTES_8;
    CAN_TXHeader.FDFormat = FDCAN_CLASSIC_CAN;
    CAN_TXHeader.MessageMarker = 0x00;
    CAN_TXHeader.TxFrameType = FDCAN_DATA_FRAME;
    CAN_TXHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    CAN_TXHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    CAN_TXHeader.BitRateSwitch = FDCAN_BRS_OFF;

    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_TX_COMPLETE, FDCAN_TX_BUFFER0);
}

HAL_StatusTypeDef BSP_CAN_RegisterPidParam(uint16_t rx_id, PID_t *pid, float *param_cache,
        CAN_PID_ParamType param_type, uint8_t clear_after_update)
{
    if ((pid == NULL) || (can_pid_map_num >= CAN_PID_MAP_MAX_NUM))
    {
        return HAL_ERROR;
    }

    can_pid_map[can_pid_map_num].rx_id = rx_id;
    can_pid_map[can_pid_map_num].pid = pid;
    can_pid_map[can_pid_map_num].param_cache = param_cache;
    can_pid_map[can_pid_map_num].param_type = param_type;
    can_pid_map[can_pid_map_num].clear_after_update = clear_after_update;
    can_pid_map_num++;

    return HAL_OK;
}

HAL_StatusTypeDef BSP_CAN_RegisterPidGroup(uint16_t base_id, PID_t *pid, float param_cache[3],
        uint8_t clear_after_update)
{
    if (BSP_CAN_RegisterPidParam(base_id, pid, &param_cache[0], CAN_PID_PARAM_KP, clear_after_update) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (BSP_CAN_RegisterPidParam(base_id + 1U, pid, &param_cache[1], CAN_PID_PARAM_KI, clear_after_update) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (BSP_CAN_RegisterPidParam(base_id + 2U, pid, &param_cache[2], CAN_PID_PARAM_KD, clear_after_update) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

uint8_t BSP_CAN_GetLastPidUpdate(CAN_PID_Map_t *map, float *value)
{
    if (can_pid_update_flag == 0U)
    {
        return 0U;
    }

    if (map != NULL)
    {
        *map = can_pid_map[can_pid_update_index];
    }

    if (value != NULL)
    {
        *value = can_pid_update_value;
    }

    can_pid_update_flag = 0U;
    return 1U;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    (void)hfdcan;
    (void)RxFifo0ITs;

    HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &CAN_RXHeader, CANRX);
    BSP_CAN_HandleRxMessage(&CAN_RXHeader, CANRX);
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    (void)hfdcan;
    (void)RxFifo1ITs;

    HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO1, &CAN_RXHeader, CANRX);
    BSP_CAN_HandleRxMessage(&CAN_RXHeader, CANRX);
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t BufferIndexes)
{
    (void)hfdcan;
    (void)BufferIndexes;
}

void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t TxEventFifoITs)
{
    (void)hfdcan;
    (void)TxEventFifoITs;
}
