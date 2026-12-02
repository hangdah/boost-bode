#ifndef APP_APP_LIBRARIES_BODE_SWEEP_H_
#define APP_APP_LIBRARIES_BODE_SWEEP_H_

#include "control_types.h"

/* CCS 中选择的测量对象，对应开环、单电流 PI 或双 PI 工作点。 */
typedef enum
{
    BODE_OFF = 0,
    BODE_PLANT,
    BODE_CURRENT_LOOP,
    BODE_VOLTAGE_LOOP
} BodeMode;

/* Bode_Status 的取值，在 CCS 中用来观察扫频进度和结束原因。 */
typedef enum
{
    BODE_DISABLED = 0,
    BODE_WAIT_ARM,
    BODE_BAD_CONFIG,
    BODE_WAIT_RUN,
    BODE_READY,
    BODE_RUNNING,
    BODE_DONE,
    BODE_STOPPED,
    BODE_DISARMED,
    BODE_TRIP,
    BODE_LIMIT
} BodeStatus;

typedef struct
{
    Uint16 Mode;
    float SampleRateHz;     /* 实测 SEQ1 中断频率，单位 Hz。 */
    float StartHz;
    float StopHz;
    Uint16 PointsPerDecade;
    float Amplitude;        /* 正弦峰值，单位为占空比或 A。 */
    float Duty;             /* 功率级测试的开环占空比工作点。 */
    float CurrentRef;       /* 电流环测试的电流参考值，单位 A。 */
    float VoutLimit;        /* 扫频实验的输出电压关断值，单位 V。 */
    float ILimit;           /* 扫频实验的电感电流关断值，单位 A。 */
} BodeConfig;

/* Mode 在时基启动前锁定，其他字段在 Arm 校验通过后锁定。 */
extern volatile BodeConfig Bode_Config;
extern volatile Uint16 Bode_Arm;    /* 1 允许软启动，已许可后清零会关断 PWM。 */
extern volatile Uint16 Bode_Start;  /* 就绪后写 1 开始扫频。 */
extern volatile Uint16 Bode_Stop;   /* 写 1 撤掉扰动，控制器维持原工作点。 */
extern volatile Uint16 Bode_Status;

extern Uint16 Bode_Enabled;          /* 本次上电是否选择了扫频模式。 */
extern Uint16 Bode_Injecting;        /* 本次 ADC 样本是否应用扫频扰动。 */

void Bode_Init(BoostController *p);
void Bode_Service(BoostController *p);
Uint16 Bode_PowerAllowed(void);
float Bode_RiseTarget(float normalTarget);
void Bode_CheckOperatingPoint(const BoostController *p);
Uint16 Bode_BeginSample(BoostController *p);
float Bode_InjectCurrentReference(float reference, float minValue, float maxValue);
float Bode_InjectDuty(const BoostController *p);
void Bode_Collect(const BoostController *p);

#endif /* APP_APP_LIBRARIES_BODE_SWEEP_H_ */
