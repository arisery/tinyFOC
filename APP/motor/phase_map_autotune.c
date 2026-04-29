#include "phase_map_autotune.h"

#include "cmsis_os.h"
#include "main.h"
#include "string.h"

#define PHASE_MAP_STORAGE_MAGIC   (0x50484D50u) // 'PHMP'
#define PHASE_MAP_STORAGE_VERSION (1u)

/*
 * Set this macro to a reserved flash address if you want persistent storage.
 * Example:
 * #define PHASE_MAP_FLASH_ADDRESS (FLASH_BASE + (128u * 1024u) - FLASH_PAGE_SIZE)
 *
 * IMPORTANT:
 * 1) the flash area must be reserved by linker script and not used by code/data.
 * 2) this module erases one full flash page when saving.
 */
#ifndef PHASE_MAP_FLASH_ADDRESS
#define PHASE_MAP_FLASH_ADDRESS (0u)
#endif

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t map;
    uint32_t crc;
    uint32_t crc_mirror;
} phase_map_storage_t;

static uint32_t PhaseMap_CalcCrc(const phase_map_storage_t *data)
{
    return (data->magic ^ ((uint32_t)data->version << 16) ^ data->map ^ 0xA5A55A5Au);
}

static int32_t PhaseMap_UnwrapDelta(int32_t delta, int32_t cpr)
{
    int32_t half = cpr / 2;
    if (delta > half)
    {
        delta -= cpr;
    }
    else if (delta < -half)
    {
        delta += cpr;
    }
    return delta;
}

static uint8_t PhaseMapStorage_Load(PHASE_MAP_ORDER *map)
{
#if (PHASE_MAP_FLASH_ADDRESS != 0u)
    const phase_map_storage_t *stored = (const phase_map_storage_t *)(PHASE_MAP_FLASH_ADDRESS);
    uint32_t crc;

    if (map == NULL)
    {
        return 0u;
    }

    if (stored->magic != PHASE_MAP_STORAGE_MAGIC)
    {
        return 0u;
    }

    if (stored->version != PHASE_MAP_STORAGE_VERSION)
    {
        return 0u;
    }

    if (stored->map >= (uint16_t)PHASE_MAP_COUNT)
    {
        return 0u;
    }

    crc = PhaseMap_CalcCrc(stored);
    if ((stored->crc != crc) || (stored->crc_mirror != (~crc)))
    {
        return 0u;
    }

    *map = (PHASE_MAP_ORDER)stored->map;
    return 1u;
#else
    (void)map;
    return 0u;
#endif
}

static uint8_t PhaseMapStorage_Save(PHASE_MAP_ORDER map)
{
#if (PHASE_MAP_FLASH_ADDRESS != 0u)
    phase_map_storage_t payload;
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0u;
    uint64_t raw64[2] = {0u, 0u};
    uint32_t address = PHASE_MAP_FLASH_ADDRESS;
    uint32_t page = 0u;

    if ((map < PHASE_MAP_ABC) || (map >= PHASE_MAP_COUNT))
    {
        return 0u;
    }

    payload.magic = PHASE_MAP_STORAGE_MAGIC;
    payload.version = PHASE_MAP_STORAGE_VERSION;
    payload.map = (uint16_t)map;
    payload.crc = PhaseMap_CalcCrc(&payload);
    payload.crc_mirror = ~payload.crc;

    memcpy(raw64, &payload, sizeof(payload));

    HAL_FLASH_Unlock();

    page = (address - FLASH_BASE) / FLASH_PAGE_SIZE;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = page;
    erase.NbPages = 1;

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0u;
    }

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address, raw64[0]) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0u;
    }

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address + 8u, raw64[1]) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0u;
    }

    HAL_FLASH_Lock();
    return 1u;
#else
    (void)map;
    return 0u;
#endif
}

static float PhaseMap_RunCandidate(ENCODER_DATA *encoder, FOC_DATA *foc, PHASE_MAP_ORDER map, const PHASE_MAP_TUNE_CONFIG *cfg, int32_t *delta_count)
{
    int32_t start_raw;
    int32_t end_raw;
    int32_t delta;
    float phase = 0.0f;
    uint16_t i;

    BLDC_SetPhaseMap(map);

    for (i = 0u; i < cfg->align_time_ms; i++)
    {
        FOC_voltage(foc, 0.0f, cfg->align_voltage, 0.0f);
        osDelay(1u);
    }

    start_raw = (int32_t)encoder->get_raw_angle();

    for (i = 0u; i < cfg->scan_time_ms; i++)
    {
        phase += cfg->electrical_speed_rad_per_s * 0.001f;
        phase = fmodf_pos(phase, M_2PI);
        FOC_voltage(foc, 0.0f, cfg->scan_voltage, phase);
        osDelay(1u);
    }

    end_raw = (int32_t)encoder->get_raw_angle();
    delta = PhaseMap_UnwrapDelta(end_raw - start_raw, ENCODER_CPR);

    if (delta_count != NULL)
    {
        *delta_count = delta;
    }

    Foc_Pwm_LowSides();
    osDelay(cfg->settle_time_ms);

    return (float)delta;
}

void PhaseMapAutotune_DefaultConfig(PHASE_MAP_TUNE_CONFIG *cfg)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->align_voltage = 0.6f;
    cfg->scan_voltage = 0.8f;
    cfg->electrical_speed_rad_per_s = 12.0f;
    cfg->align_time_ms = 200u;
    cfg->scan_time_ms = 350u;
    cfg->settle_time_ms = 30u;
    cfg->min_valid_delta_count = 30;
    cfg->force_relearn = 0u;
}

void PhaseMapAutotune_FailSafeStop(void)
{
    Foc_Pwm_LowSides();
    Foc_Pwm_Stop();
    HAL_GPIO_WritePin(MOTOR_ENABLE_GPIO_Port, MOTOR_ENABLE_Pin, GPIO_PIN_RESET);
}

PHASE_MAP_TUNE_STATUS PhaseMapAutotune_LoadOrRun(ENCODER_DATA *encoder,
                                                  FOC_DATA *foc,
                                                  const PHASE_MAP_TUNE_CONFIG *cfg_in,
                                                  PHASE_MAP_TUNE_RESULT *result)
{
    PHASE_MAP_TUNE_CONFIG cfg;
    PHASE_MAP_ORDER loaded_map;
    PHASE_MAP_ORDER best_map = PHASE_MAP_ABC;
    float best_score = -1e9f;
    int32_t best_delta = 0;
    uint8_t i;

    if ((encoder == NULL) || (foc == NULL))
    {
        return PHASE_MAP_TUNE_ERR_PARAM;
    }

    if (encoder->get_raw_angle == NULL)
    {
        return PHASE_MAP_TUNE_ERR_ENCODER;
    }

    PhaseMapAutotune_DefaultConfig(&cfg);
    if (cfg_in != NULL)
    {
        cfg = *cfg_in;
    }

    if (cfg.force_relearn == 0u)
    {
        if (PhaseMapStorage_Load(&loaded_map) != 0u)
        {
            BLDC_SetPhaseMap(loaded_map);
            if (result != NULL)
            {
                result->map = loaded_map;
                result->delta_count = 0;
                result->score = 0.0f;
                result->loaded_from_storage = 1u;
            }
            return PHASE_MAP_TUNE_LOADED_FROM_STORAGE;
        }
    }

    for (i = 0u; i < (uint8_t)PHASE_MAP_COUNT; i++)
    {
        int32_t delta = 0;
        float score = PhaseMap_RunCandidate(encoder, foc, (PHASE_MAP_ORDER)i, &cfg, &delta);
        if (score > best_score)
        {
            best_score = score;
            best_delta = delta;
            best_map = (PHASE_MAP_ORDER)i;
        }
    }

    if (best_delta < cfg.min_valid_delta_count)
    {
        PhaseMapAutotune_FailSafeStop();
        return PHASE_MAP_TUNE_ERR_NO_VALID_MAP;
    }

    BLDC_SetPhaseMap(best_map);
    Foc_Pwm_LowSides();

    if (result != NULL)
    {
        result->map = best_map;
        result->delta_count = best_delta;
        result->score = best_score;
        result->loaded_from_storage = 0u;
    }

    if (PhaseMapStorage_Save(best_map) != 0u)
    {
        return PHASE_MAP_TUNE_OK;
    }

    return PHASE_MAP_TUNE_OK_NO_STORAGE;
}
