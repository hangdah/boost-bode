# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

TI C2000 (TMS320F28335) 微逆变器 600 W 同步整流 Boost 升压变换器控制程序（`dah_boost_600w`）。CCS 12.8.0 工程，TI CGT 22.6.1.LTS，COFF 格式，FPU32 硬件浮点。

### 硬件规格基准

`600w_boost_spec.md` 是功率级硬件规格的权威来源：

| 项目 | 规格 |
| --- | --- |
| 整流方式 | 同步整流 |
| 额定功率 | 600 W |
| 输入/输出电压 | 30～60 V / 75 V |
| 开关频率 | 160 kHz |
| 电感 | 46 µH ±20% |
| 输入电容 | 220 µF ×2 插件电解 + 33 µF ×2 贴片电解 + 2.2 µF ×2 1206 陶瓷 |
| 输出电容 | 220 µF ×4 插件电解 + 33 µF ×2 贴片电解 + 4.7 µF ×4 1206 陶瓷 + 100 nF ×1 1206 陶瓷 |

修改 PWM、电压目标、电流限幅、死区、ADC 标定、保护阈值或控制器参数时，必须同时核对该规格和实际硬件。

## 构建与调试

- **IDE**: Code Composer Studio 12.8.0，打开 `.ccsproject` 即可导入工程
- **CCS 项目名**: `dah_boost_600w`（见 `.project`）。注意 `.launches/dah_boost_v5_for_double_direction.launch` 是旧工程遗留的启动配置，名称不代表本工程
- **编译器**: TI C2000 CGT 22.6.1.LTS (`D:/apps/ccstudio/ccs/tools/compiler/ti-cgt-c2000_22.6.1.LTS`)
- **输出**: `Debug/dah_boost_600w.out`
- **调试器**: XDS100v1 USB JTAG (`targetConfigs/TMS320F28335.ccxml`，注意是 v1 不是 v2)
- **构建**: CCS IDE 中点 Build，或在 CCS 环境命令行执行 `gmake -C Debug all`

### ⚠️ 链接配置当前不一致（重要）

- `.cproject` / `.ccsproject` 声明 `LINKER_COMMAND_FILE=28335_RAM_lnk.cmd`（RAM 调试），但**该文件不存在于工程中**
- 现有构建产物（`Debug/makefile` + `Debug/dah_boost_600w.map`）实际链接的是 `DSP2833x_Librsries/F28335.cmd`（Flash）+ `DSP2833x_Librsries/DSP2833x_Headers_nonBIOS.cmd` + `IQmath.lib`；map 显示 `.TI.ramfunc` 装载于 FLASHD、运行于 RAML0，**最后一次实际构建是 Flash 部署**
- `_FLASHOK` 已在 `APP/APP_Libraries/control_types.h` 中定义为 `1`，`APP/boost_app.c` 中的 ramfunc memcpy 生效（与 Flash 链接一致）
- **后果**: 当前已有 `Debug/makefile` 可以完成 Flash 构建，但 CCS 重新生成构建文件后可能重新引用缺失的
  `28335_RAM_lnk.cmd`。迁移工程或重新生成配置前先确定部署方案：
  - **Flash 部署**（与现有产物一致）：把工程链接器设置改为 `DSP2833x_Librsries/F28335.cmd`
  - **RAM 调试**：恢复/补齐 `28335_RAM_lnk.cmd`，并把 `_FLASHOK` 置 0
- `DSP2833x_Headers_nonBIOS.cmd`（外设寄存器映射）两种方式都必须留在链接列表内

## 代码架构

### 核心设计模式：句柄架构 (Handle-based Architecture)

全部控制状态封装在 `APP/APP_Libraries/control_types.h` 的 `BoostController` 结构体中，包含四个子结构：

| 子结构 | 用途 |
|--------|------|
| `Flags` | 状态机状态(`StateM`)、故障标志(`Error`)、控制模式和前馈标志 |
| `PwmValues` | PWM 频率/占空比/TBPRD/死区参数 |
| `AdcValues` | 采样值：`IL`(电感电流)、`Vout`(输出电压)、`Vin`(输入电压)、`Iout`(输出电流) + 标定系数 |
| `ControlValues` | PI/SMC、`V_Ref`/`I_Ref`/`u`、前馈/反馈分量、阈值、占空比限幅 |

`APP/boost_app.c` 中定义全局静态实例 `boost_converter`，通过 `GetBoostHandle()` getter 供各中断服务函数访问（adc.c, timer0.c, timer1.c）。

### 控制策略

**控制模式选择**（枚举定义于 `APP/APP_Libraries/control_types.h`，当前值在 `APP/control_config.c` 的 `Control_Init()` 中设置）:

| 模式 | 枚举值 | `CtrlMode` | 说明 |
|------|--------|-----------|------|
| 双闭环（当前默认） | `CTRL_MODE_DUAL_LOOP` | 0 | 电压外环 PI/SMC → 电流内环 PI/SMC |
| 电流单环 | `CTRL_MODE_SINGLE_LOOP` | 1 | 仅电流内环，I_Ref 由软启斜坡直接给定 |
| 开环 | `CTRL_MODE_OPEN_LOOP` | 2 | 占空比由软启斜坡直接给定，无反馈 |

电流内环可选两种算法（`InnerLoopMode`）:
- `INNER_LOOP_PI` = 0（当前默认）：增量式 PI
- `INNER_LOOP_SMC` = 1：滑模控制（已实现，未激活）

切换方式：修改 `Control_Init()` 中 `CtrlMode`、`InnerLoopMode` 和 `OuterLoopMode` 的赋值。

**双闭环 PI 控制**（外环电压，内环电流）:
- `PI_ComputeIncremental_AntiWindup()`: 通用增量式 PI + 抗积分饱和（仅当输出未饱和时才更新积分累加器），电压外环和电流内环共用
- 在 `adc_isr()` 中调用 `Control_Loop_Compute()`: 根据 `CtrlMode` / `InnerLoopMode` 选择计算路径
- 当前双环 PI 模式包含两路前馈：
  `I_Ref = IRef_Feedback + IRef_FF`，`u = Duty_Feedback + Duty_FF`
- 每个 PI 环的参数和状态封装在 `PIController` 结构体中（`ctr.V_Loop` / `ctr.I_Loop`）
- `PI_ComputeIncremental_AntiWindupLimited()` 临时移动 PI 输出范围，为前馈分量预留空间；合成结果再次限幅
- `PWM_Update()`: 将 `u` 写入 `EPwm1Regs.CMPA.half.CMPA`（CMPA = TBPRD × duty）

**SMC 滑模控制器**（已实现，定义于 `SMController` 结构体）:
- 控制律: `D = D_eq + K * sat(S / Phi)`
- `D_eq = 1 - Vin/Vout`（Boost 稳态等效控制；Vout < 0.5V 时置 0 防除零），`S = IL_ref - IL`（滑模面=电流误差）
- `sat()` 为边界层饱和函数，在 ±Phi 范围内线性，范围外硬切换，消除抖振
- 参数: `K=0.05`, `Phi=0.5`, 输出限幅 [0.1, 0.7]
- 关键函数: `SMC_Init()` 位于 `APP/control_config.c`，`SMC_Reset()` / `SMC_Compute()` 位于 `APP/control_algorithm.c`
- 注意: Vin 已纳入 ADC 采样和线性标定，SMC 上电前仍必须确认 Vin/Vout 采样值和标定系数有效

**当前前馈实现**:

- 输入电压前馈：`Duty_FF = VinFF_Gain × (1 - Vin / V_Ref)`，叠加到电流 PI 输出
- 输出电流前馈：完整目标为 `IoutFF_Gain × V_Ref × Iout / Vin`，实际量乘以0～1渐入系数后叠加到电压PI输出
- 默认参数：`VinFF_Gain=1.0`、`IoutFF_Gain=0.5`、`VinFF_Min=20V`、
  `VRefFF_Min=30V`、`IoutFF_Min=0.1A`
- 当前仅输出电流前馈默认使能，输入电压前馈关闭；输出前馈仅在`Run`且模式/采样条件有效时Active
- 输入前馈使用 `VRef_Inv` 缓存，实时路径不执行 `Vin/V_Ref` 除法
- 输出前馈无 Counter/Divider，每次有效控制调用保留一次 `/Vin`；约50 ms渐入只使用加法和乘法
- 输出电流前馈失效时立即清零，再次有效时从0渐入；输入电压前馈仍无Blend

**PWM 同步采样** (ePWM 触发 ADC):
- 当前有效路径为 SEQ1：SOCA 在 ePWM1 向下计数到 CMPB 时提前触发，使 ADC 实际保持时刻接近 TBCTR=0；CMPB 目标值为 72 ticks，并随 CMPA 动态限幅 → `Process_Valley_Samples()`（读 RESULT0-3）→ `Control_Loop_Compute()` → `PWM_Update()`
- ePWM 已在 TBCTR=PRD 产生 SOCB，但 `ADC_Init()` 中 `EPWM_SOCB_SEQ2=0`，因此 SEQ2/`Process_Peak_Samples()` 当前不会由 PWM 触发
- `INT_MOD_SEQ1=1`，SEQ1 每完成两次序列请求一次中断；在 160 kHz PWM 下，快速控制路径静态推算约 80 kHz
- ADC 结果经 IIR 低通滤波 (`IIR_ALPHA=0.001f`) 和线性标定转为物理量（物理量 = Gain × ADC电压 + Offset）
- ADC 使用双序列器和同步采样模式 (`SMODE_SEL=1`)

**采样处理函数对 ADC 结果的映射**:

| ADCRESULT | 物理量 | 当前状态 |
| --- | --- | --- |
| RESULT0 / RESULT4 | `IL` | SEQ1和SEQ2均使用标定换算 |
| RESULT1 / RESULT5 | `Vout` | SEQ1和SEQ2均使用标定换算 |
| RESULT2 / RESULT6 | `Vin` | SEQ1和SEQ2均使用标定换算 |
| RESULT3 / RESULT7 | `Iout` | SEQ1和SEQ2均使用标定换算 |

四路信号都有独立的Gain/Offset，当前有效的`Process_Valley_Samples()`已使用真实标定赋值，固定测试值仅保留为注释。
闭环功率测试前仍必须用已知输入核对原始码、极性和标定结果。

### 中断系统架构

| 中断源 | PIE/CPU | 周期 | 功能 |
|--------|---------|------|------|
| ADC SEQ1（SEQ2 触发当前关闭） | PIE Group1 INT6 | 静态推算约 80 kHz | **快速环**: ADC 采样 → 前馈/反馈控制 → PWM 更新 |
| CPU Timer1 | XINT13 (CPU) | 5ms (150MHz, 5000μs) | **慢速环**: 状态机 `State_M` |
| CPU Timer0 | PIE Group1 INT7 | 10ms 配置（main.c 未调用 `Timer0_Init`） | 备用快速环（未启用；ISR 仅调 `Adc_Sample_Process`=谷值采样，PI/PWM 更新被注释） |

中断优先级: ADC (CPU INT1) > Timer1 (CPU INT13)

**重要**: Timer1 ISR (`APP/timer1.c`) 中 `SlowP(p)` 被注释掉了，当前仅执行 `State_M(p)`。软件保护 OCP/OVP/UVP **未在中断中周期检测**（`SwOCP`/`SwOVP`/`SwUVP` 只被 `SlowP` 调用）。如需启用周期性软件保护，需先核对阈值与调度周期，再恢复该调用。

### 状态机

`APP/APP_Libraries/control_types.h` 中的 `StateM` 枚举定义五个状态：

```
Init → Wait(1.5s延时) → Rise(参考斜坡) → Run(正常运行) → Err(故障锁死)
```

- **Init**: 清除故障标志，转 Wait
- **Wait**: 延时约 1.5s（300 次 × 5ms Timer1），等待电源稳定，转 Rise
- **Rise**: 按`CtrlMode`斜坡——双环`V_Ref` 60→75 V（步长0.015 V/5 ms）；单环`I_Ref` 1→12 A（步长0.04 A/5 ms）；开环`u` 0.1→0.2（步长0.002/5 ms）。首次进入时复位PI/SMC并使能PWM，斜坡完成后转Run
- **Run**: 正常运行，当前双环 PI 与两路前馈在 ADC 中断中持续运行（当前 ISR 中无慢速保护）
- **Err**: 关闭 PWM，锁死（需复位恢复）

### 保护功能

| 保护 | 阈值 | 延时计数 | 检测位置 |
|------|------|----------|----------|
| 软件 OCP | IL > 15A (Run态) | 100 次 (500ms) | `SwOCP()` via `SlowP()` |
| 软件 OVP | Vout > 150V | 20 次 (100ms) | `SwOVP()` via `SlowP()` |
| 软件 UVP | Vout < 25V (Run态) | 100 次 (500ms) | `SwUVP()` via `SlowP()` |
| 输出短路 | Iout > 15A && Vout < 7.5V | 立即 | `ShortOff()`（已实现但未被调度） |
| 硬件 TZ | TZ1 引脚 + 软件 `TZFRC.OST` | 单次触发 | ePWM 硬件关断 (TZ_FORCE_LO) |

⚠️ `SlowP()` 和 `ShortOff()` 当前都**未被任何中断调用** → 软件保护实际不生效，目前仅靠硬件 TZ1。
所有软件保护触发后设置故障标志并转入 Err 状态，调用 `PWM_Disable()`（写 `TZFRC.bit.OST=1`）关闭 PWM；`PWM_Enable()` 清 `TZCLR.bit.OST`。

### 其他模块

- **MPPT** (`APP/mppt.c` + `mppt.h`): 扰动观察法 (P&O) 数据结构和函数，**未集成**到 Boost 控制环路
- **exit** (`APP/exit.c`): XINT1 外部中断/按键初始化（GPIO12），main.c 未调用
- **LED** (`APP/led.c` + `led.h`): GPIO64-68 (LED5-1) 与 GPIO10-11 (LED6-7)；Timer1 ISR 中 LED1 每 5 ms 翻转，ADC ISR 使用 LED5 标记执行时间

### 关键参数速查

- CPU 频率: 150 MHz；PWM 频率: 160 kHz（增减计数模式，`TBPRD = 150e6/(2×160e3)`）
- `pwm.Ts = 2/PWM_Freq = 12.5µs`，当前与约 80 kHz 控制调用周期对应，不是 6.25µs 的 PWM 物理周期
- 硬件输出目标/双环 `RISE_V_TARGET`: 75 V；当前默认双环 PI；占空比范围: [0.1, 0.7]
- PI 参数: `V_Ki=80.5714`, `V_Kp=0.3583`；`I_Ki=1143478.4318/TBPRD`, `I_Kp=487.0020/TBPRD`；`Ki_Ts=Ki*Ts` 预乘
- 电压环限幅: OutMax=3.0 A, OutMin=0；误差钳位 ±5 V
- 死区: `pwm.DeadTime=0.1` µs，写入 `DBRED=DBFED=15` 个 TBCLK @150 MHz（HSPCLKDIV=CLKDIV=1）
- 标定系数: `IL=7.5602*x-0.0194`，`Vout=39.749*x-0.1848`，`Vin=25.151*x-0.3459`，`Iout=4.9667*x-0.0147`

### 文件依赖关系

```
main.c
 └── boost_app.h → 应用初始化、调度启动和后台任务

boost_app.c
 ├── function.h → 控制模块兼容聚合入口
 ├── adc.h      → ADC_Init(), adc_isr()
 ├── timer1.h   → Timer1_Init(), Timer1_Start()
 ├── epwm.h     → EPWM1_Init() 和时基控制
 ├── led.h      → LED_Init()
 ├── dac.h      → DAC 调试初始化和后台服务
 └── sci.h      → SCI-A初始化和后台轮询通信

adc.c / timer0.c / timer1.c  → 通过 GetBoostHandle() 获取 BoostController 指针
control_config.c    → 控制模式及PI/SMC参数初始化
control_algorithm.c → PI/SMC/前馈与高速控制环
control_sampling.c  → ADC采样结果处理
control_pwm.c       → PWM参数、占空比更新与启停
control_state.c     → 状态机、软启动与软件保护
exit.c     → XINT1 外部中断 (未使用)
```

### 编码注意事项

- 时间关键函数使用 `#pragma CODE_SECTION(func, ".TI.ramfunc")` 放置到 RAM 运行（Flash 构建时由 boost_app.c 的 memcpy 从 FLASHD 拷贝到 RAML0）
- 寄存器访问需 `EALLOW`/`EDIS` 保护
- ADC 结果低 4 位为无效位，需 `>> 4` 右移获取 12 位值
- COFF 格式（非 ELF），`.cproject` 中 `OUTPUT_FORMAT=COFF`
- 位域操作通过 TI 的位域结构体（如 `EPwm1Regs.CMPA.half.CMPA`），注意 `.half.` 用于 16 位访问
- 头文件 include 路径依赖外部目录 `D:\AAAstudy\DSPF28335_Program\DSP2833x_Libraries\DSP2833x_common\include` 和 `...\headers\include`（`.cproject` 中配置，本工程 `DSP2833x_Librsries/` 仅为板级源文件副本）
- 链接使用 `IQmath.lib`、快速浮点补充库和 `rts2800_fpu32.lib`；map 中 `FS$$DIV` 来自
  `rts2800_fpu32_fast_supplement_coff.lib:div_f32.obj`

### 当前已知高风险项

- SEQ1 使用固定采样值，不能直接用于真实闭环功率实验。
- 软件 OCP/OVP/UVP 与短路检测未被当前调度调用，不能替代硬件 TZ。
- 输出电流前馈具有约50 ms渐入，输入电压前馈仍无Blend；在线切换需在低功率条件下验证。
- ADC ISR 约 80 kHz 仅为静态推算，必须用 GPIO 实测。
- 电压 SMC 的 `VoltageLoopTs` 仍按旧时间基准计算，启用前必须结合实际 ISR 频率重新核对。

## Notes

（预留）
