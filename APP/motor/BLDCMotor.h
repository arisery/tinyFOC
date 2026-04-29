#ifndef BLDCMotor_H
#define BLDCMotor_H

#include "general_def.h"
#include "tim.h"
#include "arm_math.h"


// 电机类型
#define MOTOR_PM3510 1
#define MOTOR_DJI2312 0

#define lf 0
#define rf 0
#define lb 0
#define rb 1

#define N_BASE 3.0f               // 3S电池
#define BATVEL (4.0f * N_BASE)    // 电池电压
#define INVBATVEL (1.0f / BATVEL) // 电池电压的倒数

#define PRE_CALIBRATED 0 // 第一次运行时先设�?，上电后校准电机，获取了下面的参数后写在下面；设置为1，则直接使用下面的参�?
#if MOTOR_DJI2312 // 电机类型
#if PRE_CALIBRATED
#define MPTOR_P 7u              // 电机极对�?#define MOTOR_RS 0.135551453f   // 相电�?#define MOTOR_LS 2.4615214e-05f // 相电�?#define MOTOR_FLUX 0.0f         // 磁链
#define MOTOR_OFFSET 3997       // 电机偏移�?#define MOTOR_DIRECTION CCW     // 电机方向
#else
#define MPTOR_P 0u              // 电机极对�?#define MOTOR_RS 0.0f           // 相电�?#define MOTOR_LS 0.0f           // 相电�?#define MOTOR_FLUX 0.0f         // 磁链
#define MOTOR_OFFSET 0.0f       // 电机偏移�?#define MOTOR_DIRECTION UNKNOWN // 电机方向
#endif

// 电机参数相关定义 （梯度加减速不能太大，不然波形在减速时会出现断崖式下跌，位移步数短看不出来，拉大后很明显！！！�?#define MOTOR_INERTIA 0.0001f               // 转动惯量 [A/(turn/s^2)]，含义为电机轴以1转每秒的加速度运转时需要提供的用于加速消耗的电流，需要根据电机轴重量和所带负载来进行调试�?#define MOTOR_CURRENT_RAMP_RATE 0.001f      // 电流爬升力矩 [Nm/s]
#define MOTOR_VEL_RAMP_RATE 160.0f          // 转速爬升速度 [(turn/s)/s]
#define MOTOR_TRAJ_VEL 160.0f               // 梯形轨迹控制模式下最大转�?[turn/s] (设定值应当小于或等于 MOTOR_VEL_LIMIT)
#define MOTOR_TRAJ_ACCEL 40.0f              // 梯形轨迹控制模式下加速度 [(turn/s)/s]
#define MOTOR_TRAJ_DECEL 40.0f              // 梯形轨迹控制模式下减速度 [(turn/s)/s]
#define MOTOR_TORQUE_CONST 0.0f             // 转矩常数 [Nm/A]
#define MOTOR_TORQUE_LIMIT 0.0f             // 转矩限制�?[Nm] (该值限制的是实际运行中电机的转�?torque) 一般设置为电机最大允许转�?#define MOTOR_VEL_LIMIT 168.0f              // 转速限制�?[turn/s] (turn/s = 最大转速rpm / 60) 一般设置为电机最大允许转�?#define MOTOR_VOLTAGE_LIMIT 12.0f           // 电机电压限制�?[V]
#define MOTOR_CURRENT_LIMIT 6.0f            // 电机电流限制�?[A] (该值限制的是实际运行中电机的相电流 foc->i_q_filt) 一般设置为电机最大允许电�?#define MOTOR_CURRENT_CTRL_P_GAIN 0.0f      // 电流环增益，在校准过程中自动计算得出，也可自行设�?(Auto)
#define MOTOR_CURRENT_CTRL_I_GAIN 0.0f      // 电流环积分增益，在校准过程中自动计算得出，也可自行设�?(Auto)
#define MOTOR_CURRENT_CTRL_BANDWIDTH 230.0f // 电流环带宽[rad/s]，范�?(2~60000)
#define MOTOR_INPUT_CURRENT 5.0f            // 目标电流
#define MOTOR_INPUT_TORQUE 0.0f             // 目标力矩
#define MOTOR_INPUT_VELOCITY 0.0f           // 目标转�?#define MOTOR_INPUT_POSITION 0.0f           // 目标位置

// PID参数
#define MOTOR_IQ_PID_KP 0.0f
#define MOTOR_IQ_PID_KI 0.0f
#define MOTOR_IQ_PID_KD 0.0f
#define MOTOR_ID_PID_KP 0.0f
#define MOTOR_ID_PID_KI 0.0f
#define MOTOR_ID_PID_KD 0.0f
#define MOTOR_VEL_PID_KP 0.40f
#define MOTOR_VEL_PID_KI 0.0040f // 不可太大，否则会导致电机激烈抖动，以后想做无感时切换就不顺畅了
#define MOTOR_VEL_PID_KD 0.0f
#define MOTOR_POS_PID_KP 165.0f // 可以看回正时速度是否快准�?#define MOTOR_POS_PID_KI 0.0f
#define MOTOR_POS_PID_KD 0.0f

/*单电流环时：      限幅值没有什么约束但是不能大于母线电�?根号3，否则会导致电流环输出超�?**电流速度环时�?   因为要先经过速度环，然后再把速度环的值传给电流环，所以电流环的限幅为母线电压/根号3，速度环的限幅为最大电流�?**电流速度位置环时：把位置环的限幅设为电机最大转速即可，电流环的限幅为母线电�?根号3，速度环的限幅为最大电流�?**
**位置环的限幅不可过大，不然会有很大的过充一下子就报警告了！！！
*/
#define CURRENT_PID_MAX_OUT ((BATVEL) / _SQRT3)
#define IQ_PID_MAX_OUT CURRENT_PID_MAX_OUT
#define IQ_PID_MAX_IOUT CURRENT_PID_MAX_OUT
#define ID_PID_MAX_OUT CURRENT_PID_MAX_OUT
#define ID_PID_MAX_IOUT CURRENT_PID_MAX_OUT
#define VEL_PID_MAX_OUT MOTOR_CURRENT_LIMIT
#define VEL_PID_MAX_IOUT MOTOR_CURRENT_LIMIT
#define POS_PID_MAX_OUT (MOTOR_VEL_LIMIT / 1.3f)
#define POS_PID_MAX_IOUT (MOTOR_VEL_LIMIT / 1.3f)
#endif

#if MOTOR_PM3510 // 电机类型
#if PRE_CALIBRATED
#if lf
#define MPTOR_P 11u              // 电机极对�?#define MOTOR_RS 1.73649645f     // 相电�?#define MOTOR_LS 0.000637838093f // 相电�?#define MOTOR_FLUX 0.0f          // 磁链
#define MOTOR_OFFSET 2552        // 电机偏移�?#define MOTOR_DIRECTION CW       // 电机方向
#endif
#if rf
#define MPTOR_P 11u              // 电机极对�?#define MOTOR_RS 1.74725103f     // 相电�?#define MOTOR_LS 0.000649235852f // 相电�?#define MOTOR_FLUX 0.0f          // 磁链
#define MOTOR_OFFSET 14868       // 电机偏移�?#define MOTOR_DIRECTION CCW      // 电机方向
#endif
#if lb
#define MPTOR_P 11u              // 电机极对�?#define MOTOR_RS 1.72242999f     // 相电�?#define MOTOR_LS 0.000622660271f // 相电�?#define MOTOR_FLUX 0.0f          // 磁链
#define MOTOR_OFFSET 15772       // 电机偏移�?#define MOTOR_DIRECTION CW       // 电机方向
#endif
#if rb
#define MPTOR_P 11u              // 电机极对�?#define MOTOR_RS 1.73619509f     // 相电�?#define MOTOR_LS 0.000621680229f // 相电�?#define MOTOR_FLUX 0.0f          // 磁链
#define MOTOR_OFFSET 8001        // 电机偏移�?#define MOTOR_DIRECTION CCW      // 电机方向
#endif
#else
#define MPTOR_P 11u              // 电机极对�?#define MOTOR_RS 0.0f           // 相电�?#define MOTOR_LS 0.0f           // 相电�?#define MOTOR_FLUX 0.0f         // 磁链
#define MOTOR_OFFSET 969//160       // 电机偏移�?#define MOTOR_DIRECTION UNKNOWN // 电机方向
#endif

// 电机参数相关定义
#define MOTOR_INERTIA 0.0001f                                         // 转动惯量 [A/(turn/s^2)]，含义为电机轴以1转每秒的加速度运转时需要提供的用于加速消耗的电流，需要根据电机轴重量和所带负载来进行调试�?#define MOTOR_CURRENT_RAMP_RATE 0.001f                                // 电流爬升力矩 [Nm/s]
#define MOTOR_VEL_RAMP_RATE 15.0f                                     // 转速爬升速度 [(turn/s)/s]
#define MOTOR_TRAJ_VEL 15.0f                                          // 梯形轨迹控制模式下最大转�?[turn/s] (设定值应当小于或等于 MOTOR_VEL_LIMIT)
#define MOTOR_TRAJ_ACCEL 5.0f                                         // 梯形轨迹控制模式下加速度 [(turn/s)/s]
#define MOTOR_TRAJ_DECEL 5.0f                                         // 梯形轨迹控制模式下减速度 [(turn/s)/s]
#define MOTOR_TORQUE_CONST 0.2f                                       // 转矩常数 [Nm/A]
#define MOTOR_TORQUE_LIMIT 0.11f                                      // 转矩限制�?[Nm] (该值限制的是实际运行中电机的转�?torque) 一般设置为电机最大允许转�?#define MOTOR_VEL_LIMIT 15.75f                                        // 转速限制�?[turn/s] (turn/s = 最大转速rpm / 60) 一般设置为电机最大允许转�?#define MOTOR_VOLTAGE_LIMIT 12.0f                                     // 电机电压限制�?[V]
#define MOTOR_CURRENT_LIMIT (MOTOR_TORQUE_CONST / MOTOR_TORQUE_LIMIT) // 电机电流限制�?[A] (该值限制的是实际运行中电机的相电流 foc->i_q_filt) 一般设置为电机最大允许电�?#define MOTOR_CURRENT_CTRL_P_GAIN 0.0f                                // 电流环增益，在校准过程中自动计算得出，也可自行设�?(Auto)
#define MOTOR_CURRENT_CTRL_I_GAIN 0.0f                                // 电流环积分增益，在校准过程中自动计算得出，也可自行设�?(Auto)
#define MOTOR_CURRENT_CTRL_BANDWIDTH 230.0f                           // 电流环带宽[rad/s]，范�?(2~60000)
#define MOTOR_INPUT_CURRENT 0.4f                                      // 目标电流
#define MOTOR_INPUT_TORQUE 0.08f                                      // 目标力矩
#define MOTOR_INPUT_VELOCITY 0.0f                                     // 目标转�?#define MOTOR_INPUT_POSITION 0.0f                                     // 目标位置

// PID参数
#define MOTOR_IQ_PID_KP 0.0f
#define MOTOR_IQ_PID_KI 0.0f
#define MOTOR_IQ_PID_KD 0.0f
#define MOTOR_ID_PID_KP 0.0f
#define MOTOR_ID_PID_KI 0.0f
#define MOTOR_ID_PID_KD 0.0f
#define MOTOR_VEL_PID_KP 0.12f
#define MOTOR_VEL_PID_KI 0.0001f // 不可太大，否则会导致电机激烈抖动，以后想做无感时切换就不顺畅了
#define MOTOR_VEL_PID_KD 0.0f
#define MOTOR_POS_PID_KP 120.0f // 可以看回正时速度是否快准�?#define MOTOR_POS_PID_KI 0.0f
#define MOTOR_POS_PID_KD 0.0f

#define CURRENT_PID_MAX_OUT ((BATVEL) / _SQRT3)
#define IQ_PID_MAX_OUT CURRENT_PID_MAX_OUT
#define IQ_PID_MAX_IOUT CURRENT_PID_MAX_OUT
#define ID_PID_MAX_OUT CURRENT_PID_MAX_OUT
#define ID_PID_MAX_IOUT CURRENT_PID_MAX_OUT
#define VEL_PID_MAX_OUT MOTOR_CURRENT_LIMIT
#define VEL_PID_MAX_IOUT MOTOR_CURRENT_LIMIT
#define POS_PID_MAX_OUT (MOTOR_VEL_LIMIT - 3.0f)
#define POS_PID_MAX_IOUT (MOTOR_VEL_LIMIT - 3.0f)

#endif

// Calib
#define CURRENT_MAX_CALIB 0.5f // 校准最大电流限�?(如果电机校准的时候顿挫感严重或者动一半就不动了，就需要调大这个�?
#define VOLTAGE_MAX_CALIB 3.0f // 校准最大电压限�?如果电机校准的时候，电机没有发出“哔”的声音(就像普通电调启动的声音一�?，就需要调大这个�?

#define OFFSET_LUT_NUM 128               // 偏移量LUT�?#define COGGING_MAP_NUM 3000             // 扇区�?#define CALB_SPEED M_2PI                 // 电机转�?#define MOTOR_POLE_PAIRS_MAX 20          // 最大检测极对数（可以增加但是要注意堆的大小分配�?#define SAMPLES_PER_PPAIR OFFSET_LUT_NUM // 极对数采样数

// Control
#define BATVEL_MAX_LIMIT (BATVEL * 1.2f)         // 电池过压报错阈�?#define BATVEL_MIN_LIMIT (BATVEL / 1.5f)         // 电池低压报错阈�?#define SPEED_MAX_LIMIT (MOTOR_VEL_LIMIT * 1.2f) // 超速限�?#define TEMP_MAX_LIMIT 65.0f                     // 红温限制

// 基础配置
#define TIMER1_CLK_MHz 170                                                                                         // 定时器时钟频�?#define PWM_FREQUENCY 40000                                                                                        // PWM频率40KHz
#define PWM_MEASURE_PERIOD (float)(1.0f / (float)PWM_FREQUENCY)                                                    // PWM周期
#define CURRENT_MEASURE_HZ 1000                                                                           // 电流频率
#define CURRENT_MEASURE_PERIOD (float)(1.0f / (float)CURRENT_MEASURE_HZ)                                           // 电流周期
#define PWM_PERIOD_CYCLES (uint16_t)((TIMER1_CLK_MHz * (uint32_t)1000000u / ((uint32_t)(PWM_FREQUENCY))) & 0xFFFE) // 定时�?的周期数
#define PWM_ARR (uint16_t)(PWM_PERIOD_CYCLES / 2u)                                                                 // 3500
#define VEL_POS_HZ 5000                                                                                            // 速度位置环频�?#define VEL_POS_PERIOD (float)(1.0f / (float)VEL_POS_HZ)                                                           // 速度位置环周�?#define CURRENT_CALIBRATION_DURATION 8192                                                                         // 电流校准时间
#define DEADTIME_COMP 20u                                                                                          // 死区时间补偿
#define TS 1.0f                                                                                                    // 采样周期 (将占空比限制�?-1之间)

// 硬件配置
#define V_REG 1.65f                                                             // ADC参考电�?#define CURRENT_SHUNT_RES 0.003f                                                 // 电流采样电阻
#define CURRENT_AMP_GAIN 40.0f                                                  // 电流放大倍数
#define VIN_R1 1000.0f                                                          // 电压采样分压电阻
#define VIN_R2 10000.0f                                                         // 电压采样分压电阻
#define FAC_CURRENT ((3.3f / 4095.0f) / (CURRENT_SHUNT_RES * CURRENT_AMP_GAIN)) // 电流放大倍数
#define VOLTAGE_TO_ADC_FACTOR (((VIN_R2 + VIN_R1) / VIN_R1) * (3.3f / 4095.0f)) // 电压放大倍数

// 设置PWM占空比宏定义
#define set_dtc_a(value) __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, value) // 设置A相PWM占空�?#define set_dtc_b(value) __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, value) // 设置B相PWM占空�?#define set_dtc_c(value) __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, value) // 设置C相PWM占空�?
#pragma pack(1)
// 扇区枚举
typedef enum
{
    SECTOR_1 = 1,
    SECTOR_2,
    SECTOR_3,
    SECTOR_4,
    SECTOR_5,
    SECTOR_6
} svpwm_sector_t;

typedef struct
{
    float vbus;     // 母线电压
    float inv_vbus; // 母线电压倒数，用于计算电流和电压
    float theta;    // 角度
    float i_q_filt, i_d_filt, i_bus, i_bus_filt, power_filt;

    float i_q_temp,i_d_temp;

    float current_ctrl_integral_d, current_ctrl_integral_q; // Current error integrals
    float current_ctrl_p_gain;                              // (Auto)
    float current_ctrl_i_gain;                              // (Auto)
   float i_a; // A �����
    float i_b; // B �����
    float i_c; // C �����

    float v_a; // A ���ѹ
    float v_b; // B ���ѹ
    float v_c; // C ���ѹ

    float i_d; // D ����ϵ������FOC�е�ֱ�������
    float i_q; // Q ����ϵ������FOC�еĽ��������

    float v_d; // D ����ϵ��ѹ��FOC�е�ֱ���ѹ�� ����Ť��
    float v_q; // Q ����ϵ��ѹ��FOC�еĽ����ѹ�� ���ſ���

    float i_alpha; // Alpha ����ϵ������Clarke�任��ĵ�����
    float i_beta;  // Beta  ����ϵ������Clarke�任��ĵ�����

    float v_alpha; // Alpha ����ϵ��ѹ����Clarke�任��ĵ�ѹ��
    float v_beta;  // Beta  ����ϵ��ѹ����Clarke�任��ĵ�ѹ��

    float dtc_a; // A �� PWM ռ�ձ�
    float dtc_b; // B �� PWM ռ�ձ�
    float dtc_c; // C �� PWM ռ�ձ�

    float vd_set; // d ���ѹ����
    float vq_set; // q ���ѹ����
    float id_set; // d ���������
    float iq_set; // q ���������

    float sin_val; // ��Ƕȵ�����ֵ������FOC����
    float cos_val; // ��Ƕȵ�����ֵ������FOC����
} FOC_DATA;
#pragma pack()

extern FOC_DATA foc_data;

typedef enum
{
    PHASE_MAP_ABC = 0,
    PHASE_MAP_ACB,
    PHASE_MAP_BAC,
    PHASE_MAP_BCA,
    PHASE_MAP_CAB,
    PHASE_MAP_CBA,
    PHASE_MAP_COUNT
} PHASE_MAP_ORDER;

// Function declarations
void FOC_reset(FOC_DATA *foc);
void Foc_Pwm_LowSides(void);
void Foc_Pwm_Start(void);
void Foc_Pwm_Stop(void);
void BLDC_SetPhaseMap(PHASE_MAP_ORDER map);
PHASE_MAP_ORDER BLDC_GetPhaseMap(void);
const char *BLDC_GetPhaseMapName(PHASE_MAP_ORDER map);
void SetPwm(FOC_DATA *foc);
void Sin_Cos_Val(FOC_DATA *foc);
void Clarke(FOC_DATA *foc);
void Park(FOC_DATA *foc);
void Inv_clarke(FOC_DATA *foc);
void Inv_Park(FOC_DATA *foc);
void Svpwm_Midpoint(FOC_DATA *foc);
void Svpwm_Sector(FOC_DATA *foc);
void commonFOCOperations(FOC_DATA *foc);
void commonInverseFOCOperations(FOC_DATA *foc);
void setPhaseVoltage(FOC_DATA *foc, float Vd_set, float Vq_set, float phase);
void FOC_voltage(FOC_DATA *foc, float Vd_set, float Vq_set, float phase);
void FOC_current(FOC_DATA *foc, float Id_set, float Iq_set, float phase, float phase_vel);
#endif // BLDCMotor_H
