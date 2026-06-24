# TinyFOC 电机校准算法说明文档

## 1. 概述

校准状态机按顺序完成 4 个物理量测量 + 1 个结果应用，每一步都遵循 **START（准备）→ LOOP（迭代采集）→ END（计算结果）** 的三段式结构：

```
电阻 Rs → 电感 Ls → 方向 & 极对数 → 编码器偏移 & LUT → 应用结果
```

所有步骤都在控制环路中以 `CURRENT_MEASURE_PERIOD`（1ms，即 1kHz）为周期步进执行，而非阻塞延时，保证系统实时性。

> **注意**：当前 `CURRENT_MEASURE_HZ = 1000`（ADC 注入组中断频率），但 `TIM3_Handle` 的调用频率为 10kHz。校准状态机在 `TIM3_Handle` 中被调用，因此实际步进频率为 10kHz，时间换算使用 `CURRENT_MEASURE_HZ` 存在偏差，后续需统一为实际调用频率。

校准流程对应 `FOCMotor.h` 中定义的 `CS_STATE` 枚举，完整状态转移如下：

```
CS_MOTOR_R_START → CS_MOTOR_R_LOOP → CS_MOTOR_R_END
       ↓
CS_MOTOR_L_START → CS_MOTOR_L_LOOP → CS_MOTOR_L_END
       ↓
CS_DIR_PP_START  → CS_DIR_PP_LOOP  → CS_DIR_PP_END
       ↓
CS_ENCODER_START → CS_ENCODER_CW_LOOP → CS_ENCODER_CCW_LOOP → CS_ENCODER_END
       ↓
CS_REPORT_OFFSET_LUT → 完成
```

### 1.1 校准总耗时估算

| 步骤 | 稳定等待 | 采样/旋转 | 小计 |
|------|---------|----------|------|
| 电阻测量 | 500ms | 500ms (500次@1kHz) | ≈ 1.0s |
| 电感测量 | 5ms(锁定)+5ms(归零)+200ms(稳态) | 5ms (di/dt采集) | ≈ 0.22s |
| 方向/极对数 | 500ms | 3s (3圈@1rps) | ≈ 3.5s |
| 编码器 CW | 300ms | 1s (1圈@1rps) | ≈ 1.3s |
| 编码器 CCW | 300ms | 1s (1圈@1rps) | ≈ 1.3s |
| **总计** | | | **≈ 7.3s** |

> 校准期间电机必须能自由旋转，不可有机械卡阻。

---

## 2. 电阻测量（CS_MOTOR_R_START / LOOP / END）

### 2.1 原理

在 A-B 两相绕组之间施加恒定电压 `V`，等待电流稳定后测量稳态电流 `I`。实际施加到绕组的电压需扣除死区压降：

```
V_actual = V_applied - V_dead

Rs = V_actual / (2 × I)
```

其中 `V_dead = t_dead × f_pwm × V_dc ≈ 0.282V`（见第3.1节死区补偿），忽略死区会导致 Rs 偏大约 14%。

### 2.2 参数设计

| 参数 | 值 | 设计依据 |
|------|-----|---------|
| `CALIB_R_VOLTAGE` | 2.0V | 需要足够大以产生可测量的电流，但不能太大导致过流。对于 Rs≈0.1~1Ω 的电机，2V 产生约 1~10A 电流 |
| `CALIB_R_SETTLE_MS` | 500ms | 电气时间常数 τ = L/R，典型值 L=50μH, R=0.1Ω → τ=0.5ms。500ms 等于 1000τ，确保电流完全稳定 |
| `CALIB_R_SAMPLES` | 500 | 500 个采样点取平均，在 1kHz 下对应 500ms 采样窗口，有效抑制 ADC 噪声 |

#### 与 BLDCMotor.h 已有约束的关系

`BLDCMotor.h` 中已定义：
- `VOLTAGE_MAX_CALIB = 3.0V`：校准最大电压限制
- `CURRENT_MAX_CALIB = 0.5A`：校准最大电流限制

当前 `CALIB_R_VOLTAGE = 2.0V < VOLTAGE_MAX_CALIB`，满足电压约束。但对于低阻电机（Rs=0.05Ω），2V 会产生 I = 2/(2×0.05) = 20A，远超 `CURRENT_MAX_CALIB`。**建议后续增加电流限制逻辑**：根据 `CURRENT_MAX_CALIB` 动态调整施加电压，确保 I ≤ CURRENT_MAX_CALIB：

```c
// 建议改进：自适应校准电压
float max_voltage = CURRENT_MAX_CALIB * 2.0f * Rs_estimated; // Rs_estimated 可用上次校准值
calib_ctx.R_voltage = min(CALIB_R_VOLTAGE, max_voltage);
```

### 2.3 实现细节

- **START**：施加 `FOC_voltage(foc, 0, V, 0)`，即 Vd=0, Vq=2V, 电角度=0，将转子锁定在 d 轴方向
- **LOOP**：前 500ms 等待电流稳定（持续施加电压），之后采集 500 次 `foc->i_q` 取平均
- **END**：计算 `Rs = V / (2 * I_avg)`，电流过小（<0.01A）判定为失败

### 2.4 注意事项

- 电阻测量时电机会转动到某个固定位置并锁定，这是正常现象
- 如果电机发出异响或抖动，可能是电压过高导致饱和，应降低 `CALIB_R_VOLTAGE`
- 测量精度受电流采样偏置影响，确保上电时已完成电流零点校准（`Ia_offset/Ib_offset/Ic_offset`）

---

## 3. 电感测量（CS_MOTOR_L_START / LOOP / END）

支持两种电感测量方法，通过 `CALIB_CONTEXT.hfi_method` 选择：
- **0 = 电压阶跃法**（默认）：适用于 L > 500μH 的电机
- **1 = 高频注入法**（推荐）：适用于所有电机，特别是 L < 500μH 的小电感电机

### 3.1 PWM 死区补偿

两种方法都需要补偿 PWM 死区压降。项目参数：

| 参数 | 值 | 来源 |
|------|-----|------|
| 死区寄存器值 | 100 | tim.c 第102行 |
| 实际死区时间 | 588ns | 100 / 170MHz |
| PWM 频率 | 40kHz | BLDCMotor.h |
| 母线电压 | 12V（典型值） | — |

死区压降计算：
```
V_dead = t_dead × f_pwm × V_dc = 588ns × 40kHz × 12V = 0.282V
```

对 2V 校准电压，死区造成 **14.1%** 的误差。代码中通过 `calc_deadtime_voltage()` 预计算，在电阻和电感公式中统一扣除。

> 注意：`DEADTIME_COMP=20`（BLDCMotor.h）对应 117.6ns，与 tim.c 中实际值 588ns 不一致。代码使用 tim.c 的实际值。

---

### 3.2 方法A：电压阶跃法（hfi_method = 0）

#### 原理

施加电压阶跃 `V`，在电流上升的瞬态过程中测量电流变化率 `di/dt`。完整电路方程（含死区）：

```
V_actual = V_applied - V_dead = R·i + L·(di/dt)

L = (V_applied - V_dead - R·i) / (di/dt)
```

必须同时扣除死区压降和电阻压降，两者合计误差可达 39%：
- V_dead ≈ 0.28V，占 2V 的 14%
- R·i 在 i=5A, Rs=0.1Ω 时为 0.5V，占 2V 的 25%

#### 四阶段时序

```
阶段0（锁定）    阶段1（归零）     阶段2（阶跃+采集）   阶段3（稳态验证）
  5ms              5ms               5ms                 200ms
|-----|          |-----|           |-----|              |---------->
 施加Vd           断开输出          重新施加Vd            继续施加Vd
 转子到位         电流→0            采集L=(V-V_dead-Rs*i)/di/dt  记录I_steady
                                    ↑ 关键采集窗口
```

#### 参数设计

| 参数 | 值 | 设计依据 |
|------|-----|---------|
| `CALIB_L_VOLTAGE` | 2.0V | 施加的电压阶跃幅值，需产生足够的 di/dt |
| `CALIB_L_LOCK_MS` | 5ms | 阶段0/1 持续时间，足够让转子到位和电流归零（τ ≈ 0.5ms，5ms = 10τ） |
| `CALIB_L_RAMP_MS` | 5ms | 阶段2 di/dt 采集窗口，覆盖电流上升瞬态（约 10 个 τ） |
| `CALIB_L_SETTLE_MS` | 200ms | 阶段3 等待电流稳定，用于稳态交叉验证 |
| `CALIB_L_SAMPLES` | 50 | 最大 di/dt 采样次数（5ms 窗口内约 5 个有效采样@1kHz） |

#### 精度限制

1kHz 采样率下，5ms 窗口内仅约 5 个有效采样点。对于 L < 500μH 的电机，电流上升极快（τ < 0.5ms），1ms 采样间隔无法精确捕捉上升沿，**建议改用高频注入法**。

#### 交叉验证

稳态时 `di/dt=0`，`V_actual = Rs × I_steady`，可反推 `Rs_from_steady = (V - V_dead) / I_steady`，与电阻测量结果比对。

---

### 3.3 方法B：高频注入法（hfi_method = 1，推荐）

#### 原理

在 d 轴注入高频正弦电压 `V_hf × sin(ωt)`，测量电流响应。通过正交解调提取电感信息：

```
电路方程：V_hf·sin(ωt) = R·i + L·(di/dt)

当 ω >> R/L 时，电阻项可忽略：
  i(t) ≈ -V_hf/(ωL) × cos(ωt)

正交解调：
  I_cos = (2/N) × Σ[i(k) × cos(ωk·T)]    ← 电感分量
  I_sin = (2/N) × Σ[i(k) × sin(ωk·T)]    ← 电阻分量

  L = V_hf / (ω × |I_cos|)
  R ≈ V_hf × I_sin / (I_sin² + I_cos²)   ← 可交叉验证
```

#### 优势

| 对比项 | 电压阶跃法 | 高频注入法 |
|--------|-----------|-----------|
| 采样率要求 | 高（需捕捉 di/dt） | 低（解调自然平均） |
| 小电感精度 | 差（μH 级不可用） | 好（与电感量无关） |
| 抗噪声 | 差（单次差分放大噪声） | 好（解调滤除低频噪声） |
| 可测 Ld/Lq | 否（仅测一个方向） | 是（分别注入 d/q 轴） |
| 死区影响 | 需手动补偿 | 解调后自动抑制低频误差 |
| 实现复杂度 | 低 | 中 |

#### 参数设计

| 参数 | 值 | 设计依据 |
|------|-----|---------|
| `CALIB_HFI_VOLTAGE` | 1.0V | 注入电压幅值，需产生可测量的电流纹波，但不能太大导致饱和 |
| `CALIB_HFI_FREQ_HZ` | 1000Hz | 注入频率，需满足：>> R/L（~37Hz），<< f_pwm/10（4kHz） |
| `CALIB_HFI_SETTLE_MS` | 50ms | 注入前等待转子稳定 |
| `CALIB_HFI_CYCLES` | 20 | 注入周期数，越多精度越高，20 个周期约 20ms |

#### 注入频率选择

```
频率约束：R/L << f_hfi << f_pwm/10

典型值 R=0.1Ω, L=50μH → R/L = 2000 rad/s ≈ 318 Hz
f_hfi = 1000 Hz 满足：318 Hz << 1000 Hz << 4000 Hz ✓

对于极小电感 L=10μH → R/L = 10000 rad/s ≈ 1592 Hz
f_hfi = 1000 Hz 不满足 ω >> R/L，需提高至 5000Hz 以上
```

#### 实现细节

- **START**：初始化 HFI 参数，锁定转子到 π/2
- **LOOP（阶段0）**：等待 50ms 稳定
- **LOOP（阶段1）**：每拍注入 `Vd = V_hf × sin(ωt)`，同时采集 `i_d × sin(ωt)` 和 `i_d × cos(ωt)` 累加
- **END**：正交解调计算 `I_sin`、`I_cos`，然后 `L = V_hf / (ω × |I_cos|)`

#### 交叉验证

从同相分量可估算电阻：`R ≈ V_hf × I_sin / (I_sin² + I_cos²)`，与电阻测量结果比对。

---

### 3.4 方法选择建议

| 电机类型 | 典型 L | 推荐方法 | 原因 |
|---------|--------|---------|------|
| 大型云台电机 | > 1mH | 电压阶跃法 | τ 较大，1kHz 采样足够 |
| 常规无刷电机 | 50~500μH | **高频注入法** | 阶跃法精度不足 |
| 低电感赛车电机 | < 50μH | **高频注入法** | 阶跃法完全不可用 |

### 3.5 注意事项

- 电阻压降修正依赖 Rs 测量精度，如果 Rs 测量有误，L 也会受影响
- 对于极小电感（μH 级别），di/dt 非常大，1kHz 采样率可能不够，建议提高采样率或改用高频注入法
- 阶段1 归零时间取决于电气时间常数，对于大电感电机可能需要增大 `CALIB_L_LOCK_MS`

---

## 4. 方向与极对数检测（CS_DIR_PP_START / LOOP / END）

### 4.1 原理

以开环方式让电机旋转若干圈（电角度），同时观察编码器的变化：

- **方向**：如果编码器变化方向与开环旋转方向一致 → CW(+1)，反之 → CCW(-1)
- **极对数**：电角度旋转 N_elec 圈对应的机械角度旋转 N_mech 圈，则极对数 `P = N_elec / N_mech`

```
P = 电角度旋转圈数 / 机械角度旋转圈数
  = pp_elec_cycles / (|encoder_delta| / CPR)
```

### 4.2 参数设计

| 参数 | 值 | 设计依据 |
|------|-----|---------|
| `CALIB_DIR_VOLTAGE` | 2.0V | 开环旋转电压，需足够克服摩擦力矩和反电动势 |
| `CALIB_DIR_SPEED` | 2π rad/s | 1 转/秒的**电角速度**，转速适中便于编码器跟踪 |
| `CALIB_DIR_ROTATIONS` | 3 | 旋转 3 个**电周期**（非机械圈数），提高极对数检测精度 |
| `CALIB_DIR_SETTLE_MS` | 500ms | 旋转前等待转子稳定到开环初始位置 |
| `MOTOR_POLE_PAIRS_MAX` | 20 | 来自 `BLDCMotor.h`，极对数检测结果的上限约束 |

#### 与 BLDCMotor.h 已有参数的关系

`BLDCMotor.h` 中定义了 `CALB_SPEED = M_2PI`（校准旋转速度），与 `CALIB_DIR_SPEED` 含义相同但定义在不同位置，建议统一使用 `CALB_SPEED`。

`CALIB_DIR_ROTATIONS = 3` 表示旋转 3 个电周期。对于 11 极对电机，3 个电周期对应 3/11 ≈ 0.27 个机械圈，编码器变化约 0.27 × 65535 ≈ 17837 个计数。这个变化量足够判断方向和计算极对数。

### 4.3 实现细节

- **START**：记录编码器起始值 `encoder->raw`
- **LOOP**：每拍 `openloop_angle += ω × T`，检测电角度过零点（2π→0）来计数电周期。旋转 3 个电周期后结束
- **END**：
  - 处理编码器溢出（CPR 范围回绕）
  - 方向 = `sign(encoder_delta)`
  - 极对数 = `round(elec_angle_deg / mech_angle_deg)`
  - 结果限制在 `[1, MOTOR_POLE_PAIRS_MAX=20]` 范围内，超出则回退到 `MPTOR_P` 默认值

### 4.4 注意事项

- 开环旋转时电机可能无法精确跟踪电角度，存在滑差。旋转速度不宜过快（建议 ≤ 2π rad/s），否则滑差会导致极对数计算偏差
- 编码器溢出处理假设变化量在 ±CPR/2 范围内，对于旋转超过半圈的场景需确认是否满足
- `static float prev_angle` 在函数内使用静态变量，如果校准被中断后重启，该变量不会被重置，可能导致电周期计数错误

---

## 5. 编码器偏移校准（CS_ENCODER_START / CW_LOOP / CCW_LOOP / END）

### 5.1 原理

这是最关键的校准步骤。磁编码器存在两个问题：
1. **零位偏移**：编码器零位与电机电角度零位不一致
2. **非线性**：磁编码器在不同角度位置存在系统误差

解决方案：
1. **CW 旋转一圈**：在每个电角度位置记录编码器读数与期望值的偏差
2. **CCW 旋转一圈**：反向再记录一次，消除机械间隙（回差）
3. **两次取平均**：得到 `offset_lut[128]`，用于运行时实时补偿

### 5.2 参数设计

| 参数 | 值 | 设计依据 |
|------|-----|---------|
| `CALIB_ENC_VOLTAGE` | 2.0V | 开环旋转电压 |
| `CALIB_ENC_SPEED` | 2π rad/s | 与方向检测相同，1 转/秒电角速度 |
| `CALIB_ENC_ROTATIONS` | 1 | CW+CCW 各 1 个电周期，覆盖完整电角度范围 |
| `CALIB_ENC_SETTLE_MS` | 300ms | 每次换向前的稳定时间 |
| `OFFSET_LUT_NUM` | 128 | LUT 大小，来自 `BLDCMotor.h`，128 点在 0~2π 范围内插值精度约 2.8° |

#### 与 BLDCMotor.h 已有参数的关系

| 参数 | 值 | 说明 |
|------|-----|------|
| `OFFSET_LUT_NUM` | 128 | 偏移量 LUT 表项数 |
| `COGGING_MAP_NUM` | 3000 | 齿槽转矩补偿表项数（当前未使用） |
| `SAMPLES_PER_PPAIR` | 128 (= OFFSET_LUT_NUM) | 每极对采样数 |
| `CURRENT_CALIBRATION_DURATION` | 8192 | 电流校准持续时间（采样点数），当前未使用 |

#### ENCODER_CPR 值的影响

当前 `ENCODER_CPR = 65535`（MA600 编码器），但 MA600 实际有效分辨率为 14 位（16384）。65535 是 16 位原始值范围，包含无效位。这会导致：
- LUT 索引计算中的 `expected_raw` 偏大
- 编码器溢出处理基于 65535 而非实际分辨率

**建议**：确认 MA600 的实际 CPR 值并修正 `ENCODER_CPR`，或在 LUT 构建时使用实际有效分辨率。

#### LUT 覆盖范围说明

LUT 按**电角度** [0, 2π) 划分为 128 个区间。对于多极对电机（如 PM3510 的 11 极对），一圈机械旋转会经过 11 次电周期，因此 CW+CCW 各旋转 1 个电周期只覆盖 1/11 的机械角度范围。

**如果需要完整覆盖一圈机械角度的 LUT**，应将 `CALIB_ENC_ROTATIONS` 设为极对数值（如 11），使开环旋转覆盖完整的机械周期。当前设置为 1 个电周期，LUT 只校准了部分机械角度。

### 5.3 实现细节

- **CW_LOOP**：开环正向旋转，每拍计算 `lut_index = openloop_angle / angle_step`，将 `(actual_raw - expected_raw)` 累加到 `offset_lut[index]`
- **CCW_LOOP**：反向旋转，同样累加到 LUT（第二次遍历）
- **END**：LUT 每项除以 2（两次遍历取平均），计算平均零位偏移，标记 `calib_valid = 1`

### 5.4 注意事项

- LUT 中每个表项可能被多次写入（同一索引经过多次），当前实现为简单累加取平均，未记录每个索引的实际写入次数。如果某些索引被写入 1 次而另一些被写入 3 次，除以 2 的平均方式不精确
- 编码器偏移计算 `enc_offset_measured = enc_offset_sum / enc_sample_count` 是所有采样点的简单平均，未考虑电角度位置权重，可能不够精确

---

## 6. 结果应用（MotorCalib_ApplyResults）

校准完成后自动计算电流环增益，采用**极点配置法**：

```
电流环带宽 ωc = CURRENT_CTRL_BANDWIDTH = 230 rad/s（约 36.6 Hz）

P_gain = L × ωc     // 比例增益：电感越大需要越强的比例作用
I_gain = R / L       // 积分增益：电阻/电感比决定了积分消除稳态误差的速度
```

### 6.1 物理含义

- **P_gain**：电感 L 会阻碍电流变化，`L × ωc` 确保在带宽频率处有足够的响应速度
- **I_gain**：`R/L` 是电机的电气极点，将积分增益设为此值可以抵消电气极点，实现极点对消

### 6.2 增益计算的条件依赖

代码中增益计算有条件分支，文档需明确：

```c
// 条件1：R_measured > 0.01 时，用 L_measured 计算 P_gain
// 但如果 L_measured == 0（电感测量失败），P_gain 会被设为 0
if (calib_ctx.R_measured > 0.01f)
{
    foc->current_ctrl_p_gain = CURRENT_CTRL_BANDWIDTH * calib_ctx.L_measured;
}

// 条件2：L_measured > 1e-7 时，同时计算 P_gain 和 I_gain
// 此分支会覆盖条件1的结果
if (calib_ctx.L_measured > 1e-7f)
{
    foc->current_ctrl_p_gain = CURRENT_CTRL_BANDWIDTH * calib_ctx.L_measured;
    foc->current_ctrl_i_gain = calib_ctx.R_measured / calib_ctx.L_measured;
}
```

**问题**：条件1的判断用的是 `R_measured` 但赋值用的是 `L_measured`，逻辑不匹配。如果 R 测量成功但 L 测量失败（L=0），条件1会将 P_gain 设为 0，这是不合理的。

**建议**：删除条件1，仅保留条件2（以 L_measured 为判断依据），并在 L 测量失败时使用 `MOTOR_CURRENT_CTRL_P_GAIN` / `MOTOR_CURRENT_CTRL_I_GAIN` 的默认值。

### 6.3 同时更新的参数

| 参数 | 来源 | 说明 |
|------|------|------|
| `foc->current_ctrl_p_gain` | `L × ωc` | 电流环比例增益（仅 L 测量成功时更新） |
| `foc->current_ctrl_i_gain` | `R / L` | 电流环积分增益（仅 L 测量成功时更新） |
| `encoder->dir` |  
 方向检测 | 编码器旋转方向 (+1/-1) |
| `encoder->pole_pairs` | 极对数检测 | 电机极对数 |
| `encoder->encoder_offset` | 编码器校准 | 零位偏移 |
| `encoder->offset_lut[128]` | 编码器校准 | 非线性补偿查找表 |
| `encoder->calib_valid` | 编码器校准 | 校准有效标志 |
| `foc->inv_vbus` | 实际采样 | 母线电压倒数 |

---

## 7. 安全保护

### 7.1 当前已实现的保护

| 保护机制 | 触发条件 | 动作 |
|---------|---------|------|
| 过流保护 | `√(ia² + ib² + ic²) > CALIB_OVERCURRENT_A (10A)` | 立即停止输出，状态置为 `CALIB_OVERCURRENT` |
| 电流过小 | 电阻测量时 `I_avg < 0.01A` | 判定测量失败，可能接线断开 |
| 电感采样不足 | 电感测量时 `L_sample_count == 0` | 判定失败，无有效 di/dt 采样 |
| 电感值越界 | `L < 1e-7` 或 `L > 1.0` | 判定失败，电感值不在合理范围 |
| 有效电压异常 | 电感采集时 `V_eff = V - Rs*i < 0.01V` | 丢弃该采样点（电流过大导致电阻压降超过施加电压） |
| 极对数越界 | `pp < 1 或 pp > MOTOR_POLE_PAIRS_MAX(20)` | 回退到宏定义默认值 `MPTOR_P` |

### 7.2 遗漏的保护（建议补充）

| 保护机制 | 触发条件 | 原因 |
|---------|---------|------|
| 母线电压检查 | `vbus < BATVEL_MIN_LIMIT` 或 `vbus > BATVEL_MAX_LIMIT` | 电压异常时校准结果不可靠，Rs/Ls 计算依赖实际电压 |
| 编码器通信检查 | 编码器读数异常（如 `raw == 0` 或 `raw == 0xFFFF`） | 编码器未连接或通信失败时，方向/极对数/偏移校准无意义 |
| 校准超时 | 单步骤执行时间超过预期 2 倍 | 防止状态机卡死在某个 LOOP 状态 |
| 电机堵转检测 | 开环旋转时编码器无变化 | 电机被卡住时方向/极对数检测无效 |

---

## 8. 触发方式

校准通过遥控器拨杆触发：

| 遥控器状态 | 模式 |
|-----------|------|
| switch_ch2 = 上 | `MODE_IDLE`（空闲） |
| switch_ch2 = 中 | `MODE_CALI`（校准，自动调用 `MotorCalib_Start`） |
| switch_ch2 = 下 | `MODE_RUNNING`（运行） |

也可在代码中直接调用：

```c
MotorCalib_Start(&motor_data);
// 然后在控制循环中持续调用
MotorCalib_Step(&motor_data);
```

---

## 9. 参数调优建议

| 现象 | 可能原因 | 调整方向 |
|------|---------|---------|
| 电阻测量失败/电流太小 | 电压不够 | 增大 `CALIB_R_VOLTAGE`（但注意 `CURRENT_MAX_CALIB` 限制） |
| 校准时电机顿挫 | 电压不够克服摩擦 | 增大 `CALIB_DIR_VOLTAGE` / `CALIB_ENC_VOLTAGE` |
| 电感测量值偏大 | 未扣除死区/电阻压降 | 确认使用 `L = (V-V_dead-Rs*i)/(di/dt)` 公式；或改用高频注入法 |
| 电感测量值偏小 | 采样率不够，di/dt 采样不准 | 提高电流采样率，或改用高频注入法 |
| 编码器 LUT 不平滑 | 旋转速度太快，编码器跟踪不上 | 减小 `CALIB_ENC_SPEED` |
| 极对数检测错误 | 旋转圈数太少 | 增大 `CALIB_DIR_ROTATIONS` |
| 电流环震荡 | 带宽设置过高 | 减小 `CURRENT_CTRL_BANDWIDTH`（推荐 100~1000 rad/s） |
| 校准时过流报警 | 电压/电流超限 | 减小校准电压，或增大 `CALIB_OVERCURRENT_A` 阈值 |
| 校准后电机运行方向反 | 方向检测错误 | 检查编码器安装，增大 `CALIB_DIR_ROTATIONS` |

---

## 10. 文件结构

| 文件 | 说明 |
|------|------|
| `app/motor/motor_calibration.h` | 校准接口定义：`CALIB_CONTEXT`、`CALIB_STATUS`、公共函数声明 |
| `app/motor/motor_calibration.c` | 校准状态机实现：14 个 `CS_STATE` 步骤的完整逻辑 |
| `app/motor/FOCMotor.h` | `CS_STATE` 枚举定义、`MOTOR_STATE` 结构体 |
| `app/motor/BLDCMotor.h` | 校准相关宏：`VOLTAGE_MAX_CALIB`、`CURRENT_MAX_CALIB`、`OFFSET_LUT_NUM`、`CALB_SPEED` 等 |
| `app/User/User.c` | 集成调用：`TIM3_Handle` 中的 `MODE_CALI` 分支、遥控器触发入口 |

---

## 11. 待改进项汇总

| 优先级 | 问题 | 状态 | 建议 |
|--------|------|------|------|
| **高** | 电感测量时序逻辑缺陷：稳定后 di/dt≈0 | ✅ 已修复 | 改为四阶段时序：锁定→归零→阶跃采集→稳态验证 |
| **高** | 电感公式忽略电阻压降：L = V/(di/dt) 偏大 | ✅ 已修复 | 改为 L = (V - V_dead - Rs·i) / (di/dt) |
| **高** | 电阻/电感公式忽略死区压降：V_dead ≈ 0.28V | ✅ 已修复 | 添加 `calc_deadtime_voltage()` 预计算，R 和 L 公式中统一扣除 |
| **高** | `CALIB_R_VOLTAGE` 未与 `CURRENT_MAX_CALIB` 联动 | 待修复 | 增加自适应电压限制逻辑 |
| **高** | `ApplyResults` 中条件1 判断 R 但赋值 L | 待修复 | 删除条件1，统一以 L_measured 为判断依据 |
| **高** | `DEADTIME_COMP=20` 与 tim.c 实际死区值 100 不一致 | 待修复 | 统一死区时间定义，消除硬编码 |
| **中** | 电压阶跃法对 L<500μH 精度不足 | ✅ 已修复 | 新增高频注入法（hfi_method=1），通过正交解调测量电感 |
| **中** | 编码器 LUT 只覆盖 1 个电周期 | 待修复 | 对于多极对电机，`CALIB_ENC_ROTATIONS` 应等于极对数 |
| **中** | 缺少母线电压/编码器通信/超时/堵转保护 | 待修复 | 在 `MotorCalib_Start` 和各 LOOP 中增加检查 |
| **中** | `ENCODER_CPR = 65535` 与 MA600 实际分辨率不一致 | 待修复 | 确认并修正 CPR 值 |
| **中** | `CALIB_DIR_SPEED` 与 `CALB_SPEED` 重复定义 | 待修复 | 统一使用 `BLDCMotor.h` 中的 `CALB_SPEED` |
| **低** | `dir_pp_loop` 中 `static float prev_angle` 不可重入 | 待修复 | 改为 `CALIB_CONTEXT` 的成员变量 |
| **低** | LUT 平均方式不精确（固定除以 2） | 待修复 | 记录每个索引的实际写入次数，按次数取平均 |
| **低** | 时间换算使用 `CURRENT_MEASURE_HZ` 但实际调用频率为 10kHz | 待修复 | 统一时间基准宏定义 |
