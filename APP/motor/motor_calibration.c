#include "motor_calibration.h"
#include "general_def.h"
#include <string.h>
// 遥控器拨杆中位 → MODE_CALI → MotorCalib_Start()
//     ↓
// CS_MOTOR_R_START → R_LOOP (等稳定+采样) → R_END (算Rs)
//     ↓
// CS_MOTOR_L_START → L_LOOP (测di/dt) → L_END (算Ls)
//     ↓
// CS_DIR_PP_START  → PP_LOOP (开环旋转) → PP_END (算方向+极对数)
//     ↓
// CS_ENCODER_START → CW_LOOP → CCW_LOOP → END (算偏移+LUT)
//     ↓
// CS_REPORT_OFFSET_LUT → ApplyResults() → 自动计算电流环增益
//     ↓
// CALIB_OK → 切换到 MODE_RUNNING
// ============================================================
// 内部校准参数
// ============================================================
#define CALIB_R_VOLTAGE         2.0f    // 电阻测量施加电压 [V]
#define CALIB_R_SETTLE_MS       100     // 电阻测量等待电流稳定时间 [ms]
#define CALIB_R_SAMPLES         500     // 电阻测量采样次数

#define CALIB_L_VOLTAGE         2.0f    // 电感测量施加电压 [V]
#define CALIB_L_LOCK_MS         5       // 电感测量前锁定转子位置时间 [ms]
#define CALIB_L_RAMP_MS         5       // 电感测量 di/dt 采集窗口 [ms]（电流上升瞬态）
#define CALIB_L_SETTLE_MS       200     // 电感测量后等待电流稳定时间 [ms]（用于稳态验证）
#define CALIB_L_SAMPLES         50      // 电感测量 di/dt 采样次数

// 高频注入法参数（电感测量的高精度备选方案）
// 注意：HFI 注入频率必须远小于 PWM 频率（40kHz），且采样率需满足 Nyquist 定理（> 2×f_hfi）
#define CALIB_HFI_VOLTAGE       1.0f    // 高频注入电压幅值 [V]
#define CALIB_HFI_FREQ_HZ       500.0f  // 高频注入频率 [Hz]（必须 < f_pwm/10 = 4kHz，且满足 Nyquist）
#define CALIB_HFI_SETTLE_MS     50      // 注入前等待稳定时间 [ms]
#define CALIB_HFI_CYCLES        20      // 注入周期数（越多越精确）
#define CALIB_HFI_MIN_FREQ_HZ   100.0f  // 注入频率下限（需远大于电流环带宽 ~37Hz）

#define CALIB_DIR_VOLTAGE       2.0f    // 方向/极对数检测施加电压 [V]
#define CALIB_DIR_SPEED         (2.0f * M_PI)  // 开环旋转电角速度 [rad/s]
#define CALIB_DIR_ROTATIONS     3       // 开环旋转圈数（电角度）
#define CALIB_DIR_SETTLE_MS     500     // 旋转前等待稳定时间 [ms]

#define CALIB_ENC_VOLTAGE       2.0f    // 编码器校准施加电压 [V]
#define CALIB_ENC_SPEED         (2.0f * M_PI)  // 开环旋转电角速度 [rad/s]
#define CALIB_ENC_ROTATIONS     1       // 编码器校准旋转圈数
#define CALIB_ENC_SETTLE_MS     300     // 旋转前等待稳定时间 [ms]

#define CALIB_OVERCURRENT_A     10.0f   // 校准过流保护阈值 [A]

// 电流环增益自动计算：基于带宽
// P_gain = L * bandwidth, I_gain = R / L (极点配置)
#define CURRENT_CTRL_BANDWIDTH  230.0f  // 电流环带宽 [rad/s]

// ============================================================
// PWM 死区补偿
// ============================================================
// 死区时间导致的电压损失：
//   V_dead = t_dead × f_pwm × V_dc × sign(i)
// 其中 t_dead = DEADTIME_COMP / TIMER1_CLK_MHz
// 注意：DEADTIME_COMP=20 对应 117.6ns，但 tim.c 中实际死区寄存器值为 20（117ns）
//       两者不一致，此处使用 tim.c 中的实际值
#define CALIB_DEADTIME_NS       117     // 实际死区时间 [ns]（寄存器值20 / 170MHz）

// ============================================================
// 内部变量
// ============================================================
static CALIB_CONTEXT calib_ctx;
static MOTOR_DATA   *calib_motor = NULL;

// 前向声明
static void calib_L_loop_hfi(MOTOR_DATA *motor);

// ============================================================
// 辅助函数
// ============================================================

/** 检查是否过流 */
static int check_overcurrent(FOC_DATA *foc)
{
    float i_mag = sqrtf(SQ(foc->i_a) + SQ(foc->i_b) + SQ(foc->i_c));
    return (i_mag > CALIB_OVERCURRENT_A) ? 1 : 0;
}

/**
 * 计算死区压降
 * V_dead = t_dead × f_pwm × V_dc
 * 死区导致实际输出电压低于指令电压，校准时需扣除
 * @param vbus 母线电压 [V]
 * @return 死区导致的电压损失 [V]（正值）
 */
static float calc_deadtime_voltage(float vbus)
{
    return (CALIB_DEADTIME_NS * 1e-9f) * (float)PWM_FREQUENCY * vbus;
}

/** 将 loop_counter 转换为毫秒（假设调用频率 = CURRENT_MEASURE_HZ） */
static uint32_t loops_to_ms(uint32_t loops)
{
    return (uint32_t)(loops * 1000ul / CURRENT_MEASURE_HZ);
}

/** 毫秒转换为 loop 计数 */
static uint32_t ms_to_loops(uint32_t ms)
{
    return (uint32_t)(ms * CURRENT_MEASURE_HZ / 1000ul);
}

// ============================================================
// 公共接口
// ============================================================

CALIB_STATUS MotorCalib_Start(MOTOR_DATA *motor)
{
    if (motor == NULL)
        return CALIB_FAILED;

    calib_motor = motor;
    memset(&calib_ctx, 0, sizeof(calib_ctx));
    calib_ctx.status = CALIB_IN_PROGRESS;

    // 进入校准模式
    motor->state.Sub_State = CURRENT_CALIBRATING;
    motor->state.Cs_State  = CS_MOTOR_R_START;

    return CALIB_IN_PROGRESS;
}

CALIB_CONTEXT *MotorCalib_GetContext(void)
{
    return &calib_ctx;
}

// ============================================================
// 状态机：电阻测量 CS_MOTOR_R_START / LOOP / END
// ============================================================

/**
 * 电阻测量原理：
 * 在 A-B 两相之间施加恒定电压 V，等待电流稳定后测量稳态电流 I。
 * 实际施加到绕组的电压需扣除死区压降：
 *   V_actual = V_applied - V_dead
 * Rs = V_actual / (2 * I)，因为电流流过两相绕组（串联）。
 */
static void calib_R_start(MOTOR_DATA *motor)
{
    calib_ctx.R_voltage      = CALIB_R_VOLTAGE;
    calib_ctx.R_current_sum  = 0.0f;
    calib_ctx.R_sample_count = 0;
    calib_ctx.loop_counter   = 0;
    calib_ctx.loop_target    = ms_to_loops(CALIB_R_SETTLE_MS);

    // 预计算死区压降
    calib_ctx.V_dead = calc_deadtime_voltage(motor->components.foc->vbus);

    // 施加电压：Vd=0, Vq=校准电压, 角度=0（锁定在电角度0位置）
    FOC_voltage(motor->components.foc, 0.0f, calib_ctx.R_voltage, 0.0f);

    motor->state.Cs_State = CS_MOTOR_R_LOOP;
}

static void calib_R_loop(MOTOR_DATA *motor)
{
    calib_ctx.loop_counter++;

    // 过流保护（每拍都检查，包括等待阶段）
    if (check_overcurrent(motor->components.foc))
    {
        calib_ctx.status = CALIB_OVERCURRENT;
        motor->state.Cs_State = CS_STATE_IDLE;
        motor->state.Sub_State = SUB_STATE_IDLE;
        FOC_voltage(motor->components.foc, 0.0f, 0.0f, 0.0f);
        return;
    }

    // 等待电流稳定
    if (calib_ctx.loop_counter < calib_ctx.loop_target)
    {
        // 持续施加电压保持转子位置
        FOC_voltage(motor->components.foc, 0.0f, calib_ctx.R_voltage, 0.0f);
        return;
    }

    // 采集稳态电流（使用 i_q 作为近似相电流）
    calib_ctx.R_current_sum += motor->components.foc->i_q;
    calib_ctx.R_sample_count++;

    if (calib_ctx.R_sample_count >= CALIB_R_SAMPLES)
    {
        motor->state.Cs_State = CS_MOTOR_R_END;
    }
    else
    {
        // 继续施加电压
        FOC_voltage(motor->components.foc, 0.0f, calib_ctx.R_voltage, 0.0f);
    }
}

static void calib_R_end(MOTOR_DATA *motor)
{
    // 停止输出
    FOC_voltage(motor->components.foc, 0.0f, 0.0f, 0.0f);

    // 计算平均电流
    float I_avg = calib_ctx.R_current_sum / (float)calib_ctx.R_sample_count;

    if (ABS(I_avg) < 0.01f)
    {
        // 电流太小，测量失败
        calib_ctx.status       = CALIB_FAILED;
        motor->state.Cs_State  = CS_STATE_IDLE;
        motor->state.Sub_State = SUB_STATE_IDLE;
        return;
    }

    // 扣除死区压降后的实际电压
    float V_actual = calib_ctx.R_voltage - calib_ctx.V_dead;
    if (V_actual <= 0.0f)
    {
        // 死区压降超过施加电压，校准无效
        calib_ctx.status       = CALIB_FAILED;
        motor->state.Cs_State  = CS_STATE_IDLE;
        motor->state.Sub_State = SUB_STATE_IDLE;
        return;
    }

    // Rs = V_actual / (2 * I)，电流经过两相串联绕组
    calib_ctx.R_measured = ABS(V_actual / (2.0f * I_avg));

    // 进入电感测量
    motor->state.Cs_State = CS_MOTOR_L_START;
}

// ============================================================
// 状态机：电感测量 CS_MOTOR_L_START / LOOP / END
// ============================================================

/**
 * 电感测量原理（修正版）：
 * 采用"电压阶跃法"：先让电流归零，然后突然施加电压，在电流上升的瞬态初期采集 di/dt。
 *
 * 完整电路方程（含死区）：V_actual = V_applied - V_dead = R·i + L·(di/dt)
 * 因此：L = (V_applied - V_dead - R·i) / (di/dt)
 *
 * 必须同时扣除死区压降 V_dead 和电阻压降 R·i，否则电感测量值偏大。
 * - V_dead ≈ 0.28V（588ns × 40kHz × 12V），占 2V 的 14%
 * - R·i 在 i=5A, Rs=0.1Ω 时为 0.5V，占 2V 的 25%
 * 两者合计可达 39% 的误差。
 *
 * 时序：
 *   阶段0（锁定）：施加小电压将转子锁定到电角度 PI/2，持续 CALIB_L_LOCK_MS
 *   阶段1（归零）：断开输出，等待电流衰减到零，持续 CALIB_L_LOCK_MS
 *   阶段2（阶跃）：重新施加电压 V，在最初 CALIB_L_RAMP_MS 内采集 L = (V-V_dead-Rs*i)/(di/dt)
 *   阶段3（稳态）：继续施加电压等待电流稳定，记录稳态电流用于交叉验证
 *
 * 交叉验证：稳态时 di/dt=0，V_actual = Rs·I_steady，Rs_steady = (V-V_dead) / I_steady
 */
static void calib_L_start(MOTOR_DATA *motor)
{
    calib_ctx.L_sample_sum   = 0.0f;
    calib_ctx.L_sample_count = 0;
    calib_ctx.L_i_prev       = 0.0f;
    calib_ctx.L_i_steady     = 0.0f;
    calib_ctx.loop_counter   = 0;

    // 死区压降已在 R_start 中计算，复用 calib_ctx.V_dead

    if (calib_ctx.hfi_method == 1)
    {
        // ===== 高频注入法 =====
        calib_ctx.hfi_voltage     = CALIB_HFI_VOLTAGE;
        calib_ctx.hfi_omega       = CALIB_HFI_FREQ_HZ * 2.0f * (float)M_PI;
        calib_ctx.hfi_sin_sum     = 0.0f;
        calib_ctx.hfi_cos_sum     = 0.0f;
        calib_ctx.hfi_sample_count = 0;
        calib_ctx.hfi_phase       = 0.0f;
        calib_ctx.L_phase         = 0;
        calib_ctx.loop_target     = ms_to_loops(CALIB_HFI_SETTLE_MS);

        // 锁定转子到电角度 PI/2
        FOC_voltage(motor->components.foc, 0.0f, 0.0f, (float)(M_PI / 2.0f));
    }
    else
    {
        // ===== 电压阶跃法（默认） =====
        calib_ctx.L_voltage = CALIB_L_VOLTAGE;
        calib_ctx.L_phase   = 0;  // 阶段0：锁定转子
        calib_ctx.loop_target = ms_to_loops(CALIB_L_LOCK_MS);

        // 阶段0：施加小电压将转子锁定到电角度 PI/2
        FOC_voltage(motor->components.foc, calib_ctx.L_voltage, 0.0f, (float)(M_PI / 2.0f));
    }

    motor->state.Cs_State = CS_MOTOR_L_LOOP;
}

static void calib_L_loop(MOTOR_DATA *motor)
{
    calib_ctx.loop_counter++;

    // ===== 高频注入法分支 =====
    if (calib_ctx.hfi_method == 1)
    {
        calib_L_loop_hfi(motor);
        return;
    }

    // ===== 电压阶跃法分支 =====
    switch (calib_ctx.L_phase)
    {
    case 0:
        // ---- 阶段0：锁定转子位置 ----
        if (calib_ctx.loop_counter < calib_ctx.loop_target)
        {
            FOC_voltage(motor->components.foc, calib_ctx.L_voltage, 0.0f, (float)(M_PI / 2.0f));
            return;
        }
        // 锁定完成，进入归零阶段
        calib_ctx.L_phase      = 1;
        calib_ctx.loop_counter = 0;
        calib_ctx.loop_target  = ms_to_loops(CALIB_L_LOCK_MS);
        // 断开输出，让电流衰减到零
        FOC_voltage(motor->components.foc, 0.0f, 0.0f, (float)(M_PI / 2.0f));
        return;

    case 1:
        // ---- 阶段1：等待电流归零 ----
        if (calib_ctx.loop_counter < calib_ctx.loop_target)
        {
            FOC_voltage(motor->components.foc, 0.0f, 0.0f, (float)(M_PI / 2.0f));
            return;
        }
        // 电流已归零，准备采集 di/dt
        calib_ctx.L_phase      = 2;
        calib_ctx.loop_counter = 0;
        calib_ctx.loop_target  = ms_to_loops(CALIB_L_RAMP_MS);
        // 施加电压阶跃！
        FOC_voltage(motor->components.foc, calib_ctx.L_voltage, 0.0f, (float)(M_PI / 2.0f));
        return;

    case 2:
        // ---- 阶段2：采集 L = (V - Rs*i) / (di/dt) ----
        {
            // 过流保护
            if (check_overcurrent(motor->components.foc))
            {
                calib_ctx.status = CALIB_OVERCURRENT;
                motor->state.Cs_State  = CS_STATE_IDLE;
                motor->state.Sub_State = SUB_STATE_IDLE;
                FOC_voltage(motor->components.foc, 0.0f, 0.0f, 0.0f);
                return;
            }

            float i_d = motor->components.foc->i_d;
            // 第一拍：记录阶跃后的初始电流，不计算 di/dt（没有上一拍参考）
            if (calib_ctx.loop_counter == 1)
            {
                calib_ctx.L_i_prev = i_d;
                FOC_voltage(motor->components.foc, calib_ctx.L_voltage, 0.0f, (float)(M_PI / 2.0f));
                return;
            }

            float di_dt = (i_d - calib_ctx.L_i_prev) * (float)CURRENT_MEASURE_HZ;
            calib_ctx.L_i_prev = i_d;

            // 只在电流上升阶段（di/dt > 0）采集
            if (di_dt > 0.0f)
            {
                // 扣除死区压降和电阻压降：V_eff = V - V_dead - Rs * i
                // FOC d轴方程（含死区）：Vd - V_dead = Rs*Id + Ld*(dId/dt)
                // 因此 Ld = (Vd - V_dead - Rs*Id) / (dId/dt)
                float V_eff = calib_ctx.L_voltage - calib_ctx.V_dead - calib_ctx.R_measured * ABS(i_d);
                if (V_eff > 0.01f)  // 有效电压必须为正
                {
                    float L_sample = V_eff / di_dt;
                    calib_ctx.L_sample_sum += L_sample;
                    calib_ctx.L_sample_count++;
                }
            }

            // 持续施加电压
            FOC_voltage(motor->components.foc, calib_ctx.L_voltage, 0.0f, (float)(M_PI / 2.0f));

            // 采集窗口结束或采样数足够
            if (calib_ctx.loop_counter >= calib_ctx.loop_target || calib_ctx.L_sample_count >= CALIB_L_SAMPLES)
            {
                // 进入稳态验证阶段
                calib_ctx.L_phase      = 3;
                calib_ctx.loop_counter = 0;
                calib_ctx.loop_target  = ms_to_loops(CALIB_L_SETTLE_MS);
            }
            return;
        }

    case 3:
        // ---- 阶段3：等待电流稳定，记录稳态电流 ----
        if (calib_ctx.loop_counter < calib_ctx.loop_target)
        {
            FOC_voltage(motor->components.foc, calib_ctx.L_voltage, 0.0f, (float)(M_PI / 2.0f));
            return;
        }
        // 记录稳态电流
        calib_ctx.L_i_steady = motor->components.foc->i_d;
        // 稳态验证完成，进入 END
        motor->state.Cs_State = CS_MOTOR_L_END;
        return;

    default:
        calib_ctx.L_phase = 0;
        return;
    }
}

static void calib_L_end(MOTOR_DATA *motor)
{
    FOC_voltage(motor->components.foc, 0.0f, 0.0f, 0.0f);

    if (calib_ctx.hfi_method == 1)
    {
        // ===== 高频注入法结果计算 =====
        if (calib_ctx.hfi_sample_count == 0)
        {
            calib_ctx.status       = CALIB_FAILED;
            motor->state.Cs_State  = CS_STATE_IDLE;
            motor->state.Sub_State = SUB_STATE_IDLE;
            return;
        }

        // 正交解调：归一化
        float N = (float)calib_ctx.hfi_sample_count;
        float I_sin = 2.0f * calib_ctx.hfi_sin_sum / N;  // 同相分量（对应电阻）
        float I_cos = 2.0f * calib_ctx.hfi_cos_sum / N;  // 正交分量（对应电感）

        // L = V_hf / (ω × |I_cos|)
        // 注意：I_cos 为负值（电流滞后电压 90°），取绝对值
        float I_cos_abs = ABS(I_cos);
        if (I_cos_abs < 1e-6f)
        {
            calib_ctx.status       = CALIB_FAILED;
            motor->state.Cs_State  = CS_STATE_IDLE;
            motor->state.Sub_State = SUB_STATE_IDLE;
            return;
        }

        calib_ctx.L_measured = calib_ctx.hfi_voltage / (calib_ctx.hfi_omega * I_cos_abs);

        // 可选：从同相分量估算电阻（交叉验证）
        // R ≈ V_hf × I_sin / (I_sin² + I_cos²)
        float I_mag_sq = SQ(I_sin) + SQ(I_cos);
        if (I_mag_sq > 1e-10f)
        {
            float Rs_from_hfi = calib_ctx.hfi_voltage * I_sin / I_mag_sq;
            float Rs_error = ABS(Rs_from_hfi - calib_ctx.R_measured) / calib_ctx.R_measured;
            if (Rs_error > 0.5f)
            {
                // 交叉验证失败，可添加告警
            }
        }
    }
    else
    {
        // ===== 电压阶跃法结果计算 =====
        if (calib_ctx.L_sample_count == 0)
        {
            calib_ctx.status       = CALIB_FAILED;
            motor->state.Cs_State  = CS_STATE_IDLE;
            motor->state.Sub_State = SUB_STATE_IDLE;
            return;
        }

        // 直接取 L 采样的平均值（每拍已扣除了死区压降和电阻压降）
        calib_ctx.L_measured = calib_ctx.L_sample_sum / (float)calib_ctx.L_sample_count;

        // 交叉验证：稳态时 di/dt=0，V_actual = Rs * I_steady
        if (ABS(calib_ctx.L_i_steady) > 0.01f)
        {
            float V_actual = calib_ctx.L_voltage - calib_ctx.V_dead;
            float Rs_from_steady = ABS(V_actual / calib_ctx.L_i_steady);
            float Rs_error = ABS(Rs_from_steady - calib_ctx.R_measured) / calib_ctx.R_measured;
            if (Rs_error > 0.5f)
            {
                // 交叉验证失败，可添加告警
            }
        }
    }

    // 合理性检查：电感值应在合理范围内
    // 常见无刷电机：10μH ~ 10mH (1e-5 ~ 1e-2)
    // 下限 1e-6 (1μH)：避免除零和异常小值
    // 上限 0.1 (100mH)：覆盖所有常见电机
    if (calib_ctx.L_measured < 1e-6f || calib_ctx.L_measured > 0.1f)
    {
        calib_ctx.status       = CALIB_FAILED;
        motor->state.Cs_State  = CS_STATE_IDLE;
        motor->state.Sub_State = SUB_STATE_IDLE;
        return;
    }

    // 进入方向和极对数检测
    motor->state.Cs_State = CS_DIR_PP_START;
}

// ============================================================
// 高频注入法电感测量
// ============================================================

/**
 * 高频注入法（High-Frequency Injection, HFI）电感测量原理：
 *
 * 在 d 轴注入高频正弦电压 V_hf × sin(ωt)，测量电流响应。
 * 电路方程：V_hf·sin(ωt) = R·i + L·(di/dt)
 *
 * 当注入频率 ω 远大于 R/L（电气极点）时，电阻项可忽略：
 *   i(t) ≈ -V_hf/(ωL) × cos(ωt)
 *
 * 通过正交解调提取电流中的 cos 分量幅值：
 *   I_cos = (2/N) × Σ[i(k) × cos(ωk·T)]
 *   L = V_hf / (ω × |I_cos|)
 *
 * 同相分量（sin 解调）可用于估算电阻：
 *   I_sin = (2/N) × Σ[i(k) × sin(ωk·T)]
 *   R ≈ V_hf × I_sin / (I_sin² + I_cos²)
 *
 * 优势：
 * - 不依赖 di/dt 的离散化差分，对采样率要求低
 * - 通过解调自然滤除低频噪声和偏置
 * - 可同时测量 Ld 和 Lq（分别注入 d 轴和 q 轴）
 * - 对 μH 级小电感也能精确测量
 *
 * 前提条件：
 * - 注入频率 ω >> R/L（通常 ω > 10 × R/L）
 * - 注入频率 ω << PWM 频率（通常 < f_pwm/10）
 * - 注入电压幅值足够产生可测量的电流纹波
 */
static void calib_L_loop_hfi(MOTOR_DATA *motor)
{
    FOC_DATA *foc = motor->components.foc;

    switch (calib_ctx.L_phase)
    {
    case 0:
        // ---- 阶段0：等待转子稳定 ----
        if (calib_ctx.loop_counter < calib_ctx.loop_target)
        {
            FOC_voltage(foc, 0.0f, 0.0f, (float)(M_PI / 2.0f));
            return;
        }
        // 稳定后开始注入
        calib_ctx.L_phase      = 1;
        calib_ctx.loop_counter = 0;
        // 注入总采样点数 = 周期数 × 每周期采样数
        calib_ctx.loop_target  = (uint32_t)(CALIB_HFI_CYCLES * CURRENT_MEASURE_HZ / CALIB_HFI_FREQ_HZ);
        return;

    case 1:
        // ---- 阶段1：注入高频电压并采集 ----
        {
            // 过流保护
            if (check_overcurrent(foc))
            {
                calib_ctx.status = CALIB_OVERCURRENT;
                motor->state.Cs_State  = CS_STATE_IDLE;
                motor->state.Sub_State = SUB_STATE_IDLE;
                FOC_voltage(foc, 0.0f, 0.0f, 0.0f);
                return;
            }

            // 计算注入相位
            float phase = calib_ctx.hfi_phase;
            float sin_phase = sinf(phase);
            float cos_phase = cosf(phase);

            // 在 d 轴注入高频电压：Vd = V_hf × sin(ωt)
            float Vd_inject = calib_ctx.hfi_voltage * sin_phase;
            FOC_voltage(foc, Vd_inject, 0.0f, (float)(M_PI / 2.0f));

            // 正交解调：将电流与 sin/cos 参考信号相乘并累加
            float i_d = foc->i_d;
            calib_ctx.hfi_sin_sum += i_d * sin_phase;
            calib_ctx.hfi_cos_sum += i_d * cos_phase;
            calib_ctx.hfi_sample_count++;

            // 推进注入相位
            // 使用实际时间步长：1 / CURRENT_MEASURE_HZ = 1ms
            // 注意：如果实际调用频率不是 1kHz，需调整此处
            calib_ctx.hfi_phase += calib_ctx.hfi_omega / (float)CURRENT_MEASURE_HZ;
            if (calib_ctx.hfi_phase > (float)M_2PI * CALIB_HFI_CYCLES)
                calib_ctx.hfi_phase -= (float)M_2PI * CALIB_HFI_CYCLES;

            // 注入完成
            if (calib_ctx.loop_counter >= calib_ctx.loop_target)
            {
                motor->state.Cs_State = CS_MOTOR_L_END;
            }
            return;
        }

    default:
        calib_ctx.L_phase = 0;
        return;
    }
}

// ============================================================
// 状态机：方向与极对数检测 CS_DIR_PP_START / LOOP / END
// ============================================================

/**
 * 方向与极对数检测原理：
 * 以开环方式旋转电机若干圈，同时记录编码器的变化量。
 * - 方向：编码器变化方向与开环旋转方向一致则为 CW(+1)，反之为 CCW(-1)
 * - 极对数：编码器变化量 / (机械旋转圈数) 对应的比值
 *   实际极对数 = round(电角度旋转圈数 / 机械角度旋转圈数)
 */
static void calib_dir_pp_start(MOTOR_DATA *motor)
{
    calib_ctx.dir_openloop_angle  = 0.0f;
    calib_ctx.dir_prev_angle      = 0.0f;
    calib_ctx.dir_encoder_start   = motor->components.encoder->raw;
    calib_ctx.dir_encoder_delta   = 0;
    calib_ctx.loop_counter        = 0;
    calib_ctx.pp_elec_cycles      = 0;

    // 等待稳定
    calib_ctx.loop_target = ms_to_loops(CALIB_DIR_SETTLE_MS);

    motor->state.Cs_State = CS_DIR_PP_LOOP;
}

static void calib_dir_pp_loop(MOTOR_DATA *motor)
{
    calib_ctx.loop_counter++;

    // 阶段1：等待稳定
    if (calib_ctx.loop_counter < calib_ctx.loop_target)
    {
        FOC_voltage(motor->components.foc, 0.0f, CALIB_DIR_VOLTAGE, calib_ctx.dir_openloop_angle);
        return;
    }

    // 阶段2：开环旋转
    // 每拍增加的电角度 = 电角速度 * 控制周期
    float delta_angle = CALIB_DIR_SPEED * CURRENT_MEASURE_PERIOD;
    calib_ctx.dir_openloop_angle = normalize_angle(calib_ctx.dir_openloop_angle + delta_angle);

    // 统计电角度圈数
    if (calib_ctx.loop_counter == calib_ctx.loop_target)
    {
        calib_ctx.dir_prev_angle = calib_ctx.dir_openloop_angle;
    }
    // 检测过零点（2PI -> 0）计一圈
    if (calib_ctx.dir_prev_angle > M_PI && calib_ctx.dir_openloop_angle < M_PI)
    {
        calib_ctx.pp_elec_cycles++;
    }
    calib_ctx.dir_prev_angle = calib_ctx.dir_openloop_angle;

    // 施加开环电压
    FOC_voltage(motor->components.foc, 0.0f, CALIB_DIR_VOLTAGE, calib_ctx.dir_openloop_angle);

    // 旋转足够圈数后结束
    if (calib_ctx.pp_elec_cycles >= CALIB_DIR_ROTATIONS)
    {
        motor->state.Cs_State = CS_DIR_PP_END;
    }
}

static void calib_dir_pp_end(MOTOR_DATA *motor)
{
    FOC_voltage(motor->components.foc, 0.0f, 0.0f, 0.0f);

    // 计算编码器变化量
    calib_ctx.dir_encoder_end   = motor->components.encoder->raw;
    calib_ctx.dir_encoder_delta = calib_ctx.dir_encoder_end - calib_ctx.dir_encoder_start;

    // 处理编码器溢出（假设 CPR 范围内）
    if (calib_ctx.dir_encoder_delta > (int32_t)(ENCODER_CPR / 2))
        calib_ctx.dir_encoder_delta -= ENCODER_CPR;
    else if (calib_ctx.dir_encoder_delta < -(int32_t)(ENCODER_CPR / 2))
        calib_ctx.dir_encoder_delta += ENCODER_CPR;

    // 判断方向：开环旋转角度为正方向，编码器变化同向则为 CW
    calib_ctx.dir_measured = (calib_ctx.dir_encoder_delta > 0) ? CW : CCW;

    // 计算极对数
    // 机械旋转角度 = |编码器变化| / CPR * 360
    // 电角度旋转角度 = pp_elec_cycles * 360
    // 极对数 = 电角度 / 机械角度
    float mech_angle_deg = ABS(calib_ctx.dir_encoder_delta) * RAW_ENCODER_TO_ANGLE;
    if (mech_angle_deg > 1.0f)
    {
        float elec_angle_deg = (float)calib_ctx.pp_elec_cycles * 360.0f;
        calib_ctx.pp_measured = (uint32_t)roundf(elec_angle_deg / mech_angle_deg);
    }
    else
    {
        calib_ctx.pp_measured = MPTOR_P; // 测量失败，使用默认值
    }

    // 限制极对数范围
    if (calib_ctx.pp_measured < 1 || calib_ctx.pp_measured > MOTOR_POLE_PAIRS_MAX)
    {
        calib_ctx.pp_measured = MPTOR_P; // 使用默认值
    }

    // 进入编码器校准
    motor->state.Cs_State = CS_ENCODER_START;
}

// ============================================================
// 状态机：编码器偏移校准 CS_ENCODER_START / CW_LOOP / CCW_LOOP / END
// ============================================================

/**
 * 编码器偏移校准原理：
 * 1. 开环旋转电机一圈（CW），在每个电角度位置记录编码器读数
 * 2. 反向旋转一圈（CCW），同样记录
 * 3. 取两个方向的平均值作为零位偏移
 * 4. 同时构建 offset_lut 用于编码器线性化
 */
static void calib_enc_start(MOTOR_DATA *motor)
{
    calib_ctx.enc_openloop_angle   = 0.0f;
    calib_ctx.enc_angle_start      = 0.0f;  // CW 阶段起始角度
    calib_ctx.enc_offset_sum       = 0;
    calib_ctx.enc_sample_count     = 0;
    calib_ctx.enc_offset_measured  = 0.0f;
    calib_ctx.enc_lut_index        = 0;
    calib_ctx.enc_lut_angle_step   = M_2PI / (float)OFFSET_LUT_NUM;
    calib_ctx.loop_counter         = 0;
    calib_ctx.loop_target          = ms_to_loops(CALIB_ENC_SETTLE_MS);

    // 清空 LUT
    memset(motor->components.encoder->offset_lut, 0, sizeof(int32_t) * OFFSET_LUT_NUM);

    motor->state.Cs_State = CS_ENCODER_CW_LOOP;
}

static void calib_enc_cw_loop(MOTOR_DATA *motor)
{
    calib_ctx.loop_counter++;

    // 等待稳定
    if (calib_ctx.loop_counter < calib_ctx.loop_target)
    {
        FOC_voltage(motor->components.foc, 0.0f, CALIB_ENC_VOLTAGE, calib_ctx.enc_openloop_angle);
        return;
    }

    // 开环旋转（正向）
    float delta_angle = CALIB_ENC_SPEED * CURRENT_MEASURE_PERIOD;
    calib_ctx.enc_openloop_angle = normalize_angle(calib_ctx.enc_openloop_angle + delta_angle);

    FOC_voltage(motor->components.foc, 0.0f, CALIB_ENC_VOLTAGE, calib_ctx.enc_openloop_angle);

    // 记录编码器值与开环角度的偏差到 LUT
    // LUT 索引 = 当前电角度 / 步进角度
    uint32_t lut_idx = (uint32_t)(calib_ctx.enc_openloop_angle / calib_ctx.enc_lut_angle_step);
    if (lut_idx < OFFSET_LUT_NUM)
    {
        // 偏差 = 编码器原始值 - 期望位置（基于开环角度换算）
        int32_t expected_raw = (int32_t)((calib_ctx.enc_openloop_angle / M_2PI) * ENCODER_CPR);
        int32_t actual_raw   = motor->components.encoder->raw;
        int32_t error        = actual_raw - expected_raw;

        // 处理溢出
        if (error > (int32_t)(ENCODER_CPR / 2))
            error -= ENCODER_CPR;
        else if (error < -(int32_t)(ENCODER_CPR / 2))
            error += ENCODER_CPR;

        motor->components.encoder->offset_lut[lut_idx] += error;
    }

    // 累加偏移量（用于计算平均零位偏移）
    calib_ctx.enc_offset_sum += motor->components.encoder->raw;
    calib_ctx.enc_sample_count++;

    // 旋转一圈后切换到 CCW
    // 使用角度差判断：从起始角度累计旋转达到 2PI * CALIB_ENC_ROTATIONS
    if (calib_ctx.enc_openloop_angle - calib_ctx.enc_angle_start >= M_2PI * CALIB_ENC_ROTATIONS)
    {
        calib_ctx.loop_counter = 0;
        calib_ctx.loop_target  = ms_to_loops(CALIB_ENC_SETTLE_MS);
        calib_ctx.enc_angle_start = calib_ctx.enc_openloop_angle;  // 记录 CCW 起始角度
        motor->state.Cs_State  = CS_ENCODER_CCW_LOOP;
    }
}

static void calib_enc_ccw_loop(MOTOR_DATA *motor)
{
    calib_ctx.loop_counter++;

    // 等待稳定
    if (calib_ctx.loop_counter < calib_ctx.loop_target)
    {
        FOC_voltage(motor->components.foc, 0.0f, CALIB_ENC_VOLTAGE, calib_ctx.enc_openloop_angle);
        return;
    }

    // 开环旋转（反向）
    float delta_angle = CALIB_ENC_SPEED * CURRENT_MEASURE_PERIOD;
    calib_ctx.enc_openloop_angle = normalize_angle(calib_ctx.enc_openloop_angle - delta_angle);

    FOC_voltage(motor->components.foc, 0.0f, CALIB_ENC_VOLTAGE, calib_ctx.enc_openloop_angle);

    // 继续记录 LUT（第二次遍历，累加取平均）
    uint32_t lut_idx = (uint32_t)(calib_ctx.enc_openloop_angle / calib_ctx.enc_lut_angle_step);
    if (lut_idx < OFFSET_LUT_NUM)
    {
        int32_t expected_raw = (int32_t)((calib_ctx.enc_openloop_angle / M_2PI) * ENCODER_CPR);
        int32_t actual_raw   = motor->components.encoder->raw;
        int32_t error        = actual_raw - expected_raw;

        if (error > (int32_t)(ENCODER_CPR / 2))
            error -= ENCODER_CPR;
        else if (error < -(int32_t)(ENCODER_CPR / 2))
            error += ENCODER_CPR;

        motor->components.encoder->offset_lut[lut_idx] += error;
    }

    calib_ctx.enc_offset_sum += motor->components.encoder->raw;
    calib_ctx.enc_sample_count++;

    // 反向旋转一圈后结束
    // 使用角度差判断：从 CCW 起始角度累计旋转达到 -2PI * CALIB_ENC_ROTATIONS
    if (calib_ctx.enc_angle_start - calib_ctx.enc_openloop_angle >= M_2PI * CALIB_ENC_ROTATIONS)
    {
        motor->state.Cs_State = CS_ENCODER_END;
    }
}

static void calib_enc_end(MOTOR_DATA *motor)
{
    FOC_voltage(motor->components.foc, 0.0f, 0.0f, 0.0f);

    // 计算平均零位偏移
    if (calib_ctx.enc_sample_count > 0)
    {
        calib_ctx.enc_offset_measured = (float)calib_ctx.enc_offset_sum / (float)calib_ctx.enc_sample_count;
    }

    // 将编码器偏移写入
    motor->components.encoder->encoder_offset = (uint16_t)calib_ctx.enc_offset_measured;

    // LUT 取平均（两次遍历的累加值 / 2）
    for (int i = 0; i < OFFSET_LUT_NUM; i++)
    {
        motor->components.encoder->offset_lut[i] /= 2;
    }

    // 标记校准有效
    motor->components.encoder->calib_valid = 1;

    // 进入报告阶段
    motor->state.Cs_State = CS_REPORT_OFFSET_LUT;
}

// ============================================================
// 状态机：报告校准结果 CS_REPORT_OFFSET_LUT
// ============================================================

static void calib_report(MOTOR_DATA *motor)
{
    // 应用校准结果到 FOC 参数
    MotorCalib_ApplyResults(motor);

    // 校准完成，回到空闲状态
    motor->state.Sub_State = SUB_STATE_IDLE;
    motor->state.Cs_State  = CS_STATE_IDLE;
    calib_ctx.status       = CALIB_OK;
}

// ============================================================
// 主步进函数
// ============================================================

CALIB_STATUS MotorCalib_Step(MOTOR_DATA *motor)
{
    if (motor == NULL || calib_ctx.status != CALIB_IN_PROGRESS)
        return calib_ctx.status;

    switch (motor->state.Cs_State)
    {
    /* ---- 电阻测量 ---- */
    case CS_MOTOR_R_START:
        calib_R_start(motor);
        break;
    case CS_MOTOR_R_LOOP:
        calib_R_loop(motor);
        break;
    case CS_MOTOR_R_END:
        calib_R_end(motor);
        break;

    /* ---- 电感测量 ---- */
    case CS_MOTOR_L_START:
        calib_L_start(motor);
        break;
    case CS_MOTOR_L_LOOP:
        calib_L_loop(motor);
        break;
    case CS_MOTOR_L_END:
        calib_L_end(motor);
        break;

    /* ---- 方向与极对数 ---- */
    case CS_DIR_PP_START:
        calib_dir_pp_start(motor);
        break;
    case CS_DIR_PP_LOOP:
        calib_dir_pp_loop(motor);
        break;
    case CS_DIR_PP_END:
        calib_dir_pp_end(motor);
        break;

    /* ---- 编码器偏移 ---- */
    case CS_ENCODER_START:
        calib_enc_start(motor);
        break;
    case CS_ENCODER_CW_LOOP:
        calib_enc_cw_loop(motor);
        break;
    case CS_ENCODER_CCW_LOOP:
        calib_enc_ccw_loop(motor);
        break;
    case CS_ENCODER_END:
        calib_enc_end(motor);
        break;

    /* ---- 报告结果 ---- */
    case CS_REPORT_OFFSET_LUT:
        calib_report(motor);
        break;

    default:
        break;
    }

    return calib_ctx.status;
}

// ============================================================
// 应用校准结果
// ============================================================

void MotorCalib_ApplyResults(MOTOR_DATA *motor)
{
    FOC_DATA *foc = motor->components.foc;

    // 电流环增益自动计算：基于带宽的极点配置
    // P_gain = L * bandwidth
    // I_gain = R / L
    if (calib_ctx.R_measured > 0.01f && calib_ctx.L_measured > 1e-7f)
    {
        foc->current_ctrl_p_gain = CURRENT_CTRL_BANDWIDTH * calib_ctx.L_measured;
        foc->current_ctrl_i_gain = calib_ctx.R_measured / calib_ctx.L_measured;
    }

    // 更新编码器方向
    motor->components.encoder->dir = calib_ctx.dir_measured;

    // 更新极对数（如果检测到合理值）
    // 注意：pole_pairs 是 uint8_t，直接赋值
    if (calib_ctx.pp_measured > 0 && calib_ctx.pp_measured <= MOTOR_POLE_PAIRS_MAX)
    {
        motor->components.encoder->pole_pairs = (uint8_t)calib_ctx.pp_measured;
    }

    // 5. 更新母线电压倒数（使用实际采样值）
    if (foc->vbus > 1.0f)
    {
        foc->inv_vbus = 1.0f / foc->vbus;
    }
}
