#ifndef PHASE_MAP_AUTOTUNE_H
#define PHASE_MAP_AUTOTUNE_H

#include "BLDCMotor.h"
#include "encoder.h"
#include "stdint.h"

typedef enum
{
    PHASE_MAP_TUNE_OK = 0,
    PHASE_MAP_TUNE_LOADED_FROM_STORAGE = 1,
    PHASE_MAP_TUNE_OK_NO_STORAGE = 2,
    PHASE_MAP_TUNE_ERR_PARAM = -1,
    PHASE_MAP_TUNE_ERR_ENCODER = -2,
    PHASE_MAP_TUNE_ERR_NO_VALID_MAP = -3
} PHASE_MAP_TUNE_STATUS;

typedef struct
{
    float align_voltage;
    float scan_voltage;
    float electrical_speed_rad_per_s;
    uint16_t align_time_ms;
    uint16_t scan_time_ms;
    uint16_t settle_time_ms;
    int32_t min_valid_delta_count;
    uint8_t force_relearn;
} PHASE_MAP_TUNE_CONFIG;

typedef struct
{
    PHASE_MAP_ORDER map;
    int32_t delta_count;
    float score;
    uint8_t loaded_from_storage;
} PHASE_MAP_TUNE_RESULT;

void PhaseMapAutotune_DefaultConfig(PHASE_MAP_TUNE_CONFIG *cfg);
void PhaseMapAutotune_FailSafeStop(void);
PHASE_MAP_TUNE_STATUS PhaseMapAutotune_LoadOrRun(ENCODER_DATA *encoder,
                                                  FOC_DATA *foc,
                                                  const PHASE_MAP_TUNE_CONFIG *cfg,
                                                  PHASE_MAP_TUNE_RESULT *result);

#endif // PHASE_MAP_AUTOTUNE_H
