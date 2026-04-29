#ifndef BSP_CAN_H_
#define BSP_CAN_H_

#include "main.h"
#include "PID.h"

typedef enum
{
    CAN_PID_PARAM_KP = 0,
    CAN_PID_PARAM_KI,
    CAN_PID_PARAM_KD,
    CAN_PID_PARAM_MAX_OUT,
    CAN_PID_PARAM_MAX_IOUT
} CAN_PID_ParamType;

typedef struct
{
    uint16_t rx_id;
    PID_t *pid;
    float *param_cache;
    CAN_PID_ParamType param_type;
    uint8_t clear_after_update;
} CAN_PID_Map_t;

void BSP_CAN_init(void);
HAL_StatusTypeDef BSP_CAN_RegisterPidParam(uint16_t rx_id, PID_t *pid, float *param_cache,
        CAN_PID_ParamType param_type, uint8_t clear_after_update);
HAL_StatusTypeDef BSP_CAN_RegisterPidGroup(uint16_t base_id, PID_t *pid, float param_cache[3],
        uint8_t clear_after_update);
uint8_t BSP_CAN_GetLastPidUpdate(CAN_PID_Map_t *map, float *value);

#endif
