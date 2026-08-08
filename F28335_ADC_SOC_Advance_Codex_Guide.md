# F28335 Boost 电感电流 ADC SOC 提前触发改造指导

## 1. 任务目标

请在现有 F28335 Boost 工程中实现 ADC SOCA 提前触发，使 ADC 的实际采样保持时刻尽量落在 `TBCTR = ZERO` 附近，减小电感电流三角波引起的固定相位采样偏差。

当前参数：

- 同步 Boost；
- 输入电压：30～60 V；
- 输出电压：75 V；
- 开关频率：160 kHz；
- 电感：46 μH，容差 ±20%；
- ePWM1：上下计数模式；
- ePWM1A 由 CMPA 控制；
- ADC 的 `ACQ_PS = 5`；
- 当前 SOCA 在 `TBCTR = ZERO` 时产生。

本次只修改 ADC 触发时刻及其必要的关联配置。不要重构无关控制算法、PWM保护、死区、ADC标定或中断业务。

---

## 2. 当前代码需要先确认的问题

### 2.1 当前 SOCA 并不是提前触发

现有配置：

```c
EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;
```

SOCA 在 `TBCTR = ZERO` 时才产生。ADC收到SOC后还要经历同步、采样保持窗口及转换过程，因此实际锁存的瞬时电流会晚于 ZERO。

本次需要改为：

```c
EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_D_CMPB;
```

即在 ePWM1 向下计数且 `TBCTR = CMPB` 时产生 SOCA。若工程头文件不存在 `ET_CTR_D_CMPB`，先检查 F28335 设备头文件中的定义，不要未经核对便新增宏。F28335 对应的 `SOCASEL` 寄存器值通常为 `7`。

### 2.2 CMPB 当前已经参与 ePWM1B 的动作限定

现有代码包含：

```c
EPwm1Regs.AQCTLB.bit.CBU = AQ_CLEAR;
EPwm1Regs.AQCTLB.bit.CBD = AQ_SET;
```

因此不能直接声称“CMPB只用于ADC，不影响PWM”。在复用 CMPB 前，必须确认实际 ePWM1B 是否由死区模块从 ePWM1A 派生。

当前配置为：

```c
EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
EPwm1Regs.DBCTL.bit.POLSEL   = DB_ACTV_HIC;
EPwm1Regs.DBCTL.bit.IN_MODE  = DBA_ALL;
```

`DBA_ALL`表示死区模块以 ePWM1A 为输入产生互补输出。在确认该工程确实依靠死区模块生成最终 ePWM1A/ePWM1B 后，取消 CMPB 对 AQ B 的动作：

```c
EPwm1Regs.AQCTLB.bit.CBU = AQ_NO_ACTION;
EPwm1Regs.AQCTLB.bit.CBD = AQ_NO_ACTION;
```

修改前后必须用示波器确认 ePWM1A、ePWM1B的极性、占空比、互补关系和死区均未改变。如果 ePWM1B 确实需要 AQCTLB 的 CMPB 动作，则不要复用 ePWM1的 CMPB，应采用本文第 8 节的 ePWM2 专用触发方案。

### 2.3 现有 SOCB 当前没有触发 ADC SEQ2

ePWM1虽然生成 SOCB：

```c
EPwm1Regs.ETSEL.bit.SOCBEN  = 1;
EPwm1Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;
```

但 ADC 侧配置为：

```c
AdcRegs.ADCTRL2.bit.EPWM_SOCB_SEQ2 = 0;
```

所以当前 SOCB 不会启动 SEQ2。若现阶段只使用SEQ1，应禁用无效的SOCB及SEQ2中断，避免配置含义混乱：

```c
EPwm1Regs.ETSEL.bit.SOCBEN = 0;
AdcRegs.ADCTRL2.bit.EPWM_SOCB_SEQ2 = 0;
AdcRegs.ADCTRL2.bit.INT_ENA_SEQ2   = 0;
```

如果项目后续确实需要峰值采样，则保留相关代码，但本次不得将未启用的SEQ2误写成正在工作。

### 2.4 核对 SEQ1 中断频率

当前代码：

```c
AdcRegs.ADCTRL2.bit.INT_MOD_SEQ1 = 1;
```

它表示每完成两次SEQ1序列才触发一次ADC中断。若SOCA每个PWM周期产生一次，则160 kHz开关频率下ADC ISR只有约80 kHz。

Codex必须确认这是有意分频，还是误配置：

- 如果控制环确实计划80 kHz运行，则保留为 `1`；
- 如果需要每个PWM周期运行一次控制环，则改为 `0`；
- 不要只为提前触发SOC而擅自改变控制环频率。

---

## 3. 提前触发原理

ePWM1使用上下计数，ePWM1A的动作是：

```c
EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR;
EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;
```

若 ePWM1A 高电平对应 Boost 主开关导通，则时间关系为：

```text
向下计数：CMPA → CMPB → ZERO → 向上计数：CMPA
           开始导通   提前SOC             结束导通
```

ADC提前量近似为：

$$
t_{advance}=CMPB\times T_{TBCLK}=\frac{CMPB}{f_{TBCLK}}
$$

必须满足：

$$
0<CMPB<CMPA
$$

否则向下计数时可能在主开关导通之前就触发ADC，采到另一段电流斜坡或开关瞬态。

目标不是让SOC事件本身落在ZERO，而是让ADC采样保持的有效锁存时刻落在ZERO附近。因此初始提前量可估算为：

$$
t_{advance,initial}\approx t_{SOC-sync}+t_{ACQ}
$$

其中：

$$
t_{ACQ}=(ACQ\_PS+1)T_{ADCCLK}
$$

最终数值必须通过示波器和采样结果扫描确定，不能只依靠理论计算。

---

## 4. 修改前必须核实实际时钟

不要在没有检查工程配置的情况下固定假设 `ADCCLK = 12.5 MHz` 或 `TBCLK = 150 MHz`。

请在工程中查找并记录：

```text
SYSCLKOUT
SysCtrlRegs.HISPCP
ADC_MODCLK
AdcRegs.ADCTRL1.bit.CPS
EPwm1Regs.TBCTL.bit.HSPCLKDIV
EPwm1Regs.TBCTL.bit.CLKDIV
```

随后根据 F28335 ADC 与 ePWM 参考手册计算真实的 `ADCCLK` 和 `TBCLK`。

当前 ePWM代码设置：

```c
EPwm1Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
EPwm1Regs.TBCTL.bit.CLKDIV    = TB_DIV1;
```

若 `SYSCLKOUT = 150 MHz`，则 `TBCLK = 150 MHz`。上下计数模式下还应验证：

$$
f_{PWM}=\frac{f_{TBCLK}}{2TBPRD}
$$

160 kHz时理论 `TBPRD` 约为469。请以工程实际传入的 `tbprd` 为准。

若核实后：

- `TBCLK = 150 MHz`；
- `ADCCLK = 12.5 MHz`；
- `ACQ_PS = 5`；

则：

$$
t_{ACQ}=\frac{6}{12.5\text{ MHz}}=480\text{ ns}
$$

忽略额外同步延迟时：

$$
CMPB_{initial}\approx480\text{ ns}\times150\text{ MHz}=72
$$

所以72只能作为初始调试值，不是未经实测即可定版的常数。

---

## 5. 推荐的最小代码修改

### 5.1 增加明确的配置宏

放在合适的 ePWM 配置头文件中，并保持工程原有命名风格：

```c
#define ADC_SOC_ADVANCE_TICKS_INITIAL    72U
```

如果核算出的实际时钟不同，应同步修改该初值，并在注释中记录计算依据。

### 5.2 修改 EPWM1_Init()

在确认 CMPB 可以从 ePWM1B AQ 中释放后，将相关部分修改为：

```c
// CMPA控制功率PWM；CMPB仅作为ADC SOCA提前触发比较值。
EPwm1Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
EPwm1Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;
EPwm1Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;

EPwm1Regs.CMPB = ADC_SOC_ADVANCE_TICKS_INITIAL;

// ePWM1A仍由CMPA控制。
EPwm1Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR;
EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;

// ePWM1B由死区模块从ePWM1A派生时，CMPB不再参与AQ动作。
EPwm1Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
EPwm1Regs.AQCTLB.bit.CBU = AQ_NO_ACTION;
EPwm1Regs.AQCTLB.bit.CBD = AQ_NO_ACTION;

// 向下计数经过CMPB时产生SOCA，位置早于ZERO。
EPwm1Regs.ETSEL.bit.SOCAEN  = 1;
EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_D_CMPB;
EPwm1Regs.ETPS.bit.SOCAPRD  = ET_1ST;
EPwm1Regs.ETCLR.bit.SOCA    = 1;
```

如果头文件中缺少宏，可在核对设备头文件和参考手册后暂时使用：

```c
EPwm1Regs.ETSEL.bit.SOCASEL = 7;
```

优先使用工程自带宏，不要重复定义与设备头文件冲突的名称。

### 5.3 ADC_Init()原则上无需为“提前触发”修改触发入口

以下配置继续保留：

```c
AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;
```

因为改变的是 ePWM 产生 SOCA 的时刻，而不是 ADC 接收 SOCA 的路径。

`ACQ_PS = 5`先保持不变。不要通过减小采样窗口来凑电流读数；需要先保证ADC输入能够充分建立，再通过SOC位置补偿时间偏移。

---

## 6. 增加可调试的提前量接口

建议增加一个小型接口，便于在CCS中扫描提前量。函数位置应遵循现有模块划分，不要新建不必要的源文件。

```c
void EPWM1_SetAdcSocAdvanceTicks(Uint16 advanceTicks)
{
    Uint16 cmpaNow;

    cmpaNow = EPwm1Regs.CMPA.half.CMPA;

    if (advanceTicks < 1U)
    {
        advanceTicks = 1U;
    }

    // 为保证D_CMPB发生在D_CMPA之后，必须满足CMPB<CMPA。
    if (cmpaNow <= 1U)
    {
        advanceTicks = 1U;
    }
    else if (advanceTicks >= cmpaNow)
    {
        advanceTicks = cmpaNow - 1U;
    }

    if (advanceTicks >= EPwm1Regs.TBPRD)
    {
        advanceTicks = EPwm1Regs.TBPRD - 1U;
    }

    EPwm1Regs.CMPB = advanceTicks;
}
```

实现时还要注意：

1. CMPA采用影子寄存器，直接读取CMPA得到的值是否与当前有效比较值一致，需要结合现有占空比更新流程判断；
2. 若占空比会下降到使 `CMPA <= CMPB`，应在更新占空比时同步限制或更新CMPB；
3. 不能让该调试接口破坏保护状态、关机状态或PWM更新的原子性；
4. 若固定提前量在所有工作点均满足安全边界，可保留固定值，但必须加入编译期或运行期边界检查。

对于本项目，在理想稳态下：

$$
D\approx1-\frac{V_{in}}{V_{out}}
$$

输入60 V、输出75 V时，占空比约0.2；若 `TBPRD = 469`，则 `CMPA` 约94。因此扫描到100 ticks时可能已经违反 `CMPB < CMPA`。扫描上限必须根据当时实际CMPA决定，不能机械使用固定的40～100范围。

---

## 7. 调试与验收步骤

### 7.1 先在不开功率或低风险条件下验证数字PWM

1. 编译并确认无新增警告；
2. 检查map文件和寄存器窗口，确认代码写入预期寄存器；
3. 用示波器同时观察 ePWM1A 和 ePWM1B；
4. 确认修改前后PWM频率、占空比、互补极性和死区完全一致；
5. 确认故障联防仍能把A、B两路强制为低电平。

如果ePWM1B波形发生变化，立即停止功率测试，恢复原AQCTLB配置并改用第8节方案。

### 7.2 固定开环工作点

为了避免采样值改变后控制环自动修改占空比，先在安全的低电压、低功率、开环条件下测试：

- 固定Vin；
- 固定占空比；
- 固定负载；
- 固定 `ACQ_PS = 5`；
- 暂时不要改变ADC Gain和Offset；
- 每次只修改CMPB。

### 7.3 扫描 CMPB

根据当前CMPA筛掉非法点后，可从以下候选开始：

```text
CMPB = 20、40、60、72、80
```

每个点记录：

| 项目 | 说明 |
| --- | --- |
| CMPA、CMPB、TBPRD | 记录实际寄存器值 |
| 原始ADC码 | 不只记录换算后的电流 |
| ADC换算电流 | 使用原有Gain和Offset |
| 万用表输入平均电流 | 仅作为稳态平均值参考 |
| Vin、Vout、占空比 | 保证工况可对比 |
| ADC电流采样引脚波形 | 观察ZERO附近斜坡和尖峰 |

预期趋势：如果原来确实在ZERO之后的上升斜坡上锁存，则在合法范围内增大CMPB、让SOC更早后，ADC读数应逐渐下降。

### 7.4 最终点的判据

不要只以“ADC数值恰好等于万用表”为唯一判据。最终点应同时满足：

1. ADC采样点避开开关尖峰和振铃；
2. ADC输入在采样窗口内能够充分建立；
3. 示波器显示采样时刻接近电感电流峰谷中点；
4. 不同Vin、负载和占空比下偏差均可接受；
5. `CMPB < CMPA`在所有允许工况和瞬态中成立；
6. PWM互补关系、死区及保护功能不受影响；
7. ADC ISR频率与设计目标一致。

至少测试低、中、高输入电压和两个以上负载点。若一个固定CMPB只在单一工况准确，应继续分析触发延迟、采样放大器建立时间和开关噪声，而不是直接写死补偿电流。

---

## 8. 备选方案：使用同步 ePWM2 专门产生 ADC SOCA

出现以下任一情况时，不要复用ePWM1的CMPB：

- ePWM1B确实依赖 `AQCTLB.CBU/CBD`；
- CMPB已被其他控制逻辑使用；
- 希望功率PWM与ADC触发职责彻底分离；
- 占空比更新流程使ePWM1的CMPB边界难以维护。

此时使用ePWM2作为专用ADC触发定时器：

1. ePWM2与ePWM1使用相同TBCLK和TBPRD；
2. 通过同步链或统一启动确保两者相位固定；
3. ePWM2不输出功率PWM；
4. ePWM2的CMPB只负责 `ET_CTR_D_CMPB` SOCA；
5. ADC侧仍使用 `EPWM_SOCA_SEQ1 = 1`；
6. 修改ePWM1同步输出前，先检查ePWM2及其他PWM当前的同步和相位用途，不能破坏现有多路PWM关系。

不要仅靠分别将两个 `TBCTR` 写0来假设长期相位一定正确；应根据现有全局 `TBCLKSYNC` 启动流程和ePWM同步链完成确定性同步。

---

## 9. 本次不要顺手改动的内容

除非检查后发现它们直接阻止SOC提前触发生效，否则本次不要擅自修改：

- ADC Gain和Offset；
- PI或其他控制器参数；
- 电流参考值；
- PWM死区数值；
- Trip Zone保护逻辑；
- ADC采样通道映射；
- ISR内部控制流程；
- `ACQ_PS`；
- 同步采样模式。

但应单独记录一个待核查项：`SMODE_SEL = 1`时，F28335使用同步采样通道对，其通道选择含义不能简单按普通顺序采样理解。请依据实际ADC引脚和F28335 ADC参考手册核对 `CONV00/CONV01` 是否确实对应预期通道。本项不要与SOC提前触发改造混在同一次提交中，除非当前通道配置本身就是错误的。

---

## 10. Codex交付要求

完成后请给出：

1. 修改过的文件列表；
2. 每处寄存器修改及原因；
3. CMPB初值的计算过程及实际时钟依据；
4. 是否确认CMPB不再影响ePWM1B；
5. `CMPB < CMPA`的保证方式；
6. 当前ADC ISR实际频率；
7. 编译结果和警告情况；
8. 尚需人工示波器验证的项目；
9. 不要声称硬件验证已经完成，除非确实取得了示波器或实测数据。

建议将此次修改做成一个小而独立的Git提交，便于在PWM波形异常时快速对比或回退。

---

## 11. 参考资料

- Texas Instruments, *TMS320x2833x, 2823x Enhanced Pulse Width Modulator (ePWM) Module Reference Guide*, SPRUG04。
- Texas Instruments, *TMS320x2833x Analog-to-Digital Converter (ADC) Reference Guide*, SPRU812。
- 工程参数文件：`boost_spec.md`。

