# ADC 中断与快速控制路径说明

## 1. 文档范围

本文依据当前工程中的 `APP/adc.c`、`APP/epwm.c`、`APP/control_sampling.c`、
`APP/control_algorithm.c`、`APP/control_pwm.c` 和 `APP/APP_Libraries/control_types.h`，
说明 ADC 触发、中断、采样处理、前馈计算和 PWM 更新的实际关系。

硬件开关频率仍为 160 kHz，但“PWM 频率”“ADC 序列触发频率”和“控制函数调用频率”不能混为一谈。

## 2. 当前触发与中断配置

ePWM1 使用增减计数模式：

- 向下计数到 `CMPB` 时产生 SOCA，提前触发 ADC SEQ1，使实际采样保持时刻尽量接近 `TBCTR = 0`。
- CMPB 目标提前量为 72 ticks；PWM 更新时会同步限幅，正常运行中保持 `1 <= CMPB < CMPA`。
- `TBCTR = TBPRD` 时 ePWM 产生 SOCB，但 ADC 侧 `EPWM_SOCB_SEQ2 = 0`，SEQ2 当前不会被 SOCB 自动触发。
- `SOCAPRD = ET_1ST`，因此 SOCA 每个 PWM 周期产生一次。

ADC 的关键配置如下：

```c
AdcRegs.ADCTRL1.bit.SEQ_CASC    = 0;
AdcRegs.ADCTRL1.bit.CONT_RUN    = 0;
AdcRegs.ADCTRL1.bit.ACQ_PS      = 5;
AdcRegs.ADCTRL3.bit.SMODE_SEL   = 1;

AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;
AdcRegs.ADCTRL2.bit.INT_ENA_SEQ1   = 1;
AdcRegs.ADCTRL2.bit.INT_MOD_SEQ1   = 1;
AdcRegs.ADCTRL2.bit.EPWM_SOCB_SEQ2 = 0;
AdcRegs.ADCTRL2.bit.INT_ENA_SEQ2   = 1;
```

`INT_MOD_SEQ1 = 1` 表示 SEQ1 每完成两次序列才请求一次中断。按当前静态配置推算：

当前 `TBCLK = 150 MHz`，`ADCCLK = 12.5 MHz`，`ACQ_PS = 5` 对应 480 ns 采样窗口，
因此初始提前量取 `480 ns * 150 MHz = 72 ticks`。该数值仅为调试起点，最终需要结合示波器波形确定。

| 项目 | 频率/周期 |
| --- | --- |
| PWM 开关频率 | 160 kHz / 6.25 µs |
| SOCA 与 SEQ1 触发 | 约 160 kHz |
| ADC ISR 与 `Control_Loop_Compute()` | 约 80 kHz / 12.5 µs |

以上 80 kHz 是寄存器配置推算值，最终应使用 LED5 或独立 GPIO 示波器波形确认。

## 3. ADC 通道映射

ADC 工作在双序列器、同步采样模式。当前通道配置为：

| 结果寄存器 | 通道选择 | 软件物理量 |
| --- | --- | --- |
| `ADCRESULT0` / `ADCRESULT4` | ADCINA0 | 电感电流 `IL` |
| `ADCRESULT1` / `ADCRESULT5` | ADCINB0 | 输出电压 `Vout` |
| `ADCRESULT2` / `ADCRESULT6` | ADCINA1 | 输入电压 `Vin` |
| `ADCRESULT3` / `ADCRESULT7` | ADCINB1 | 输出电流 `Iout` |

ADC 结果右移 4 位得到 12 位码值，再按以下关系进行滤波和标定：

```text
ADC电压 = ADC码值 × 3.0 / 4095
滤波值 = 当前ADC电压 × IIR_ALPHA + 历史值 × (1 - IIR_ALPHA)
物理量 = Gain × 滤波值 + Offset
```

`IIR_ALPHA` 当前为 `0.001f`。

## 4. 当前采样状态与验证要求

当前真正执行的SEQ1采样函数`Process_Valley_Samples()`读取并滤波`ADCRESULT0~3`，
四条真实标定赋值已经启用。以下固定测试值仅保留为注释：

```c
p->adc.IL   = 2.0f;
p->adc.Vout = 40.0f;
p->adc.Vin  = 30.0f;
p->adc.Iout = 1.5f;
```

当前双环PI和前馈使用真实SEQ1换算量，但在闭环功率测试前仍必须验证同步采样通道含义、原始码、极性和Gain/Offset。

`Process_Peak_Samples()` 仍使用实际 Gain/Offset 标定，但由于 SEQ2 的 PWM 触发关闭，该路径当前不会自动执行。

## 5. ADC ISR 执行链

`adc_isr()` 被放置在 `.TI.ramfunc` 中。当前有效的 SEQ1 路径为：

```text
ePWM1 SOCA
  -> ADC SEQ1转换
  -> 每两个SEQ1序列产生一次ADCINT
  -> LED5_ON
  -> Process_Valley_Samples()
  -> Control_Loop_Compute()
  -> PWM_Update()
  -> 可选DAC采集
  -> 清除INT_SEQ1
  -> 可选SCI数据捕获
  -> PIEACK_GROUP1
  -> LED5_OFF
```

ISR 同时保留 SEQ2 分支，但当前硬件配置不会由 ePWM SOCB 触发它。

SCI 捕获顺序为 `Vin, Vout, IL, Iout`。SCI 只在 ISR 中复制数据，格式化和发送在后台任务完成。

## 6. 当前默认控制路径

`Control_Init()` 当前选择：

```c
p->flag.CtrlMode      = CTRL_MODE_DUAL_LOOP;
p->flag.OuterLoopMode = OUTER_LOOP_PI;
p->flag.InnerLoopMode = INNER_LOOP_PI;
p->flag.SoftStartEn   = SOFTSTART_ENABLE;

p->flag.VinFeedforwardEnable  = 0U;
p->flag.IoutFeedforwardEnable = 1U;
```

进入 `Run` 后，每次有效控制调用的主要关系为：

```text
输出电流前馈 IRef_FF
  + 电压PI反馈 IRef_Feedback
  -> 最终电流参考 I_Ref

输入电压前馈 Duty_FF
  + 电流PI反馈 Duty_Feedback
  -> 最终占空比 u
  -> PWM_Update()
```

PI 临时限幅会为前馈分量预留空间，合成后的 `I_Ref` 和 `u` 还会再次执行最终限幅。

## 7. 前馈在 ISR 中的计算

### 7.1 输入电压前馈

```text
Duty_FF = VinFF_Gain × (1 - Vin / V_Ref)
```

实时代码使用缓存 `VRef_Inv = 1 / V_Ref`：

```c
dutyCalculated = p->ctr.VinFF_Gain *
                 (1.0f - p->adc.Vin * p->ctr.VRef_Inv);
```

`VRef_Inv` 在控制初始化、软启动入口及双环软启动修改 `V_Ref` 后刷新，因此输入电压前馈实时路径不执行
`Vin / V_Ref` 除法。

### 7.2 输出电流前馈

```text
IRef_FF_Target = IoutFF_Gain × V_Ref × Iout / Vin
IRef_FF = IRef_FF_Target × IoutFF_Ramp
```

输出电流前馈没有独立分频计数器；每次有效控制调用都重新计算，并保留一次变量浮点除法。
`IoutFF_Ramp`每次增加`0.00025f`并限制到1，按约80 kHz控制频率静态估算约50 ms完成渐入；渐入本身只增加加法和乘法。

### 7.3 开关行为

输出电流前馈有效后从0渐入到完整目标；输入电压前馈仍无Blend。前馈使能关闭、状态不是`Run`、控制模式不允许或采样阈值无效时，对应前馈量立即清零。
输出电流前馈再次有效时重新执行约50 ms渐入。输入电压前馈在线切换仍可能造成占空比跳变，应只在低功率安全工况验证。

## 8. `pwm.Ts` 的当前含义

`PWM_Values_Init()` 当前设置：

```c
p->pwm.PWM_Freq = 160000.0f;
p->pwm.Ts = 2.0f / p->pwm.PWM_Freq;
```

所以 `pwm.Ts = 12.5 µs`，与当前约 80 kHz 控制调用周期一致，而不是 160 kHz PWM 的物理周期 6.25 µs。
修改 ADC 中断模式或启用 SEQ2 后，必须重新核对 PI 的 `Ki_Ts`、SMC 的 `VoltageLoopTs` 和所有频率说明。

## 9. 上板验证清单

- 先保持 PWM 禁止，确认 SEQ1 原始 ADC 码值和通道映射。
- 确认四路真实标定赋值保持启用，四个固定测试值保持注释状态。
- 用 LED5 或独立 GPIO 测量完整 ADC ISR 时间和实际中断频率。
- 确认 ISR 在下一次同源中断前结束并留有裕量。
- 验证 160 kHz PWM、死区、占空比限幅和 TZ1 关断。
- 在低压限流条件下验证两路前馈的方向、限幅，以及输出电流前馈约50 ms渐入过程。
- 电压 SMC 的分频时间基准仍需单独核对，不能直接按当前注释认定为 2 kHz。
