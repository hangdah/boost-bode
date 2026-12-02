#ifndef APP_APP_LIBRARIES_BODE_SWEEP_H_
#define APP_APP_LIBRARIES_BODE_SWEEP_H_

#include "control_types.h"

typedef enum
{
    BODE_PLANT = 1,     /* 开环占空比到输出电压、电感电流。 */
    BODE_CURRENT_LOOP,  /* 单电流 PI 的占空比注入点。 */
    BODE_VOLTAGE_LOOP   /* 双 PI 的电流参考注入点。 */
} BodeMode;

/* 线上的每个字节用 Uint16 保存低 8 位。多字节字段为小端，不发送 C 结构体。
 * 帧：A5 5A | 版本:1 类型:1 模式:1 频点号:2 序号:2 样本数:2
 *      采样率(mHz):4 频率(mHz):4 数据长度:2 标志:2 | 数据 | CRC16:2。
 * CRC-16/CCITT-FALSE 从版本算到数据末尾，初值 FFFF，多项式 1021。
 */
#define BODE_VERSION        1U
#define BODE_HEADER_BYTES   23U
#define BODE_RING_SIZE      512U /* 保留空槽区分满/空，最多采 511 个样本。 */
#define BODE_BLOCK_SAMPLES  16U

/* 帧头固定偏移，MATLAB 按相同顺序读写。 */
enum
{
    W_VERSION = 2, W_TYPE = 3, W_MODE = 4, W_POINT = 5, W_SEQUENCE = 7,
    W_COUNT = 9, W_FS = 11, W_FREQ = 15, W_LENGTH = 19, W_FLAGS = 21
};
#define RX_PAYLOAD_MAX 16U

typedef enum
{
    BODE_HELLO = 1,
    BODE_CONFIG,
    BODE_START,
    BODE_SET_FREQ,
    BODE_CAPTURE,
    BODE_STOP,
    BODE_PING,               /* 保活帧无回复。 */
    BODE_ACK = 0x80U,        /* 命令号 | ACK；START 在工作点稳定后回复。 */
    BODE_DATA = 0x90U,
    BODE_CAPTURE_DONE,
    BODE_ERROR = 0xFFU
} BodeFrameType;

/* HELLO 回最大采样数，START 回 READY。
 * CONFIG 数据区：幅值(u32, 1e-6 duty/A)、Duty(u32, 1e-6)、
 *                Iref(u16, mA)、OVP(u32, mV)、OCP(u16, mA)。
 * CONFIG 回复：Vout 增益/偏置、IL 增益/偏置（i32, 1e-6），TBPRD(u16)。
 * SET_FREQ 使用帧头频率和 u32 幅值，回复的 Count 是每周期 ADC 样本数。
 * CAPTURE 使用帧头 Count 和 u16 取样间隔，回复 DATA 与 CAPTURE_DONE。
 */

/* DATA 样本交错顺序，每项均为 uint16：
 * PLANT:       上一拍 CMPA, Vout 原始码, IL 原始码
 * CURRENT:     上一拍 CMPA, 同一拍 D_PI * 65535
 * VOLTAGE:     Iref_total (mA), Iref_PI (mA)
 */
#define BODE_CLIPPED   0x01U
#define BODE_ADC_RAIL  0x02U
#define BODE_SOC_MOVED 0x04U
#define BODE_OVERFLOW  0x08U
#define BODE_PWM_LATE  0x10U

/* 在 BoostScheduler_Start 前选择扫频服务。选中后，CCS 许可与 MATLAB START 均须有效。 */
extern volatile Uint16 Bode_EnableOnBoot;
extern volatile Uint16 Bode_Arm;            /* 清零关断 PWM，需复位后重新许可。 */
extern volatile Uint16 Bode_Fault;          /* 0 正常；5 TZ、6 越限、7 撤销许可。 */
extern volatile Uint16 Bode_OverflowCount;  /* 本次上电的缓存溢出次数。 */
extern Uint16 Bode_Enabled;
extern Uint16 Bode_Injecting;                /* 当前这次 ADC 控制运算是否需要注入。 */

void Bode_Init(void);
void Bode_Service(BoostController *p);
Uint16 Bode_PowerAllowed(void);
float Bode_RiseTarget(float normalTarget);
void Bode_TimerTick(const BoostController *p);
Uint16 Bode_BeginSample(BoostController *p);
float Bode_InjectCurrentReference(float reference, float minValue, float maxValue);
float Bode_InjectDuty(const BoostController *p);
void Bode_Collect(const BoostController *p);

#endif /* APP_APP_LIBRARIES_BODE_SWEEP_H_ */
