# dah_boost_bode

基于 TI TMS320F28335 的同步整流 Boost Bode 扫频工程，使用 Code Composer Studio（CCS）开发。本仓库正在从原 600 W Boost 控制工程整理为频率响应测量平台。

**当前阶段：文档与基础结构整理。源码仍运行原 Boost 控制流程，尚未实现扰动生成、逐频测量、幅相计算和扫频模式切换。**

## 测量目标

后续需要支持以下测量，并保留切换能力。这里的测量模式是待实现需求，不是现有 `CtrlMode` 的新取值。

| 测量模式 | 目标 | 后续需要明确的内容 |
| --- | --- | --- |
| 功率级频率响应 | 占空比扰动到输出电压 `Vout`、电感电流 `IL` 的响应 | 工作点、负载、闭环状态、实际注入量与响应量 |
| 电流环环路增益 | 电流内环的频率响应 | 注入点、注入前后信号、外环状态、计算符号约定 |
| 电压环环路增益 | 电压外环的频率响应 | 注入点、注入前后信号、内环与前馈状态、计算符号约定 |

闭环参考值到输出的响应不能直接当作环路增益。实现前需要分别定义每种模式的信号路径和幅相计算方法。现有开环、单电流环、双环控制模式用于建立工作点，与测量模式分开管理。

## 硬件基线

硬件参数以 [600w_boost_spec.md](600w_boost_spec.md) 为准；600 W 是额定功率，具体扫频实验应记录实际工作点。

| 项目 | 参数 |
| --- | --- |
| 功率级 | 600 W 同步整流 Boost |
| 输入 / 输出 | 30–60 V / 75 V |
| 开关频率 | 160 kHz |
| 电感 | 46 μH ±20% |
| 输入电容 | 220 μF ×2 + 33 μF ×2 + 2.2 μF ×2 |
| 输出电容 | 220 μF ×4 + 33 μF ×2 + 4.7 μF ×4 + 100 nF ×1 |

## 当前固件状态

以下为源码静态核对结果，不代表本分支已经通过硬件验证。

| 项目 | 当前实现 |
| --- | --- |
| 控制配置入口 | `APP/control_config.c` 的 `Control_Init()` |
| 默认控制 | 双环 PI，软启动开启 |
| 电压参考 | `Rise` 中从 60 V 每 5 ms 增加 0.015 V，目标 75 V |
| 电流 PI | Kp = 0.015，Ki = 75 |
| 电压 PI | Kp = 0.01，Ki = 25；输出范围 0–14 A |
| 占空比范围 | 0.1–0.7 |
| 输入电压前馈 | 默认关闭，`VinFF_Gain = 1.0` 保留 |
| 输出电流前馈 | 默认开启，`IoutFF_Gain = 0.5`，有效后约 50 ms 渐入 |
| PWM / SEQ1 触发 | 160 kHz / 每 PWM 周期一次 SOCA |
| ADC ISR / 控制调用 | `INT_MOD_SEQ1 = 1`，静态估计约 80 kHz，需实测 |
| 控制计算周期 | `pwm.Ts = 2 / PWM_Freq = 12.5 μs` |
| SEQ2 | `EPWM_SOCB_SEQ2 = 0`，未由 PWM 触发 |
| Timer1 | 5 ms，调度状态机 |
| SCI / DAC | SCI 开启，115200 baud；DAC 默认关闭 |

启动时 PWM 由单次 Trip 保持关闭；状态机 `Init → Wait（约 1.5 s）→ Rise → Run` 会在进入软启动时自动使能 PWM。当前没有扫频启动许可或扫频专用等待状态。

现有输入前馈为 `Duty_FF = VinFF_Gain * (1 - Vin / V_Ref)`，使用 `VRef_Inv` 缓存；输出前馈完整目标为 `IoutFF_Gain * V_Ref * Iout / Vin`，实际 `IRef_FF` 乘以渐入系数。任一路失效即清零，输出前馈再次有效时从零渐入。扫频时应记录这些路径的使能状态和实际生效状态。

## 代码结构与阅读顺序

```text
main.c                          初始化、启动、后台循环
APP/
  boost_app.c                   控制对象、初始化顺序、时基启动、后台服务
  control_config.c              模式、PI/SMC、标定与前馈参数
  control_algorithm.c           PI/SMC、前馈与控制计算
  control_sampling.c            ADC 换算与滤波
  control_pwm.c                 PWM 参数、占空比更新、Trip 启停
  control_state.c               状态机、软启动、软件保护函数
  adc.c / epwm.c                ADC / PWM 寄存器和快速中断
  timer1.c                      慢速状态调度
  sci.c / dac.c / led.c          通信与调试
  timer0.c / mppt.c / exit.c     当前启动流程未启用的保留模块
  APP_Libraries/                应用头文件
DSP2833x_Librsries/              TI 设备源文件、汇编、链接文件、IQmath
Libraries/                      TI 公共头文件、设备寄存器头文件、浮点库
BoostSerialMonitor.m            现有串口波形监视器
Debug/                          CCS 生成输出，不手工编辑
```

本轮简化集中在调用与依赖关系：控制对象及板级外设初始化直接在 `BoostApp_Init()` 顺序展开，减少两个内部转调函数；中断模块直接包含应用句柄和所需控制接口，句柄声明统一来自 `boost_app.h`。`function.h` 保留为兼容聚合入口。保留现有文件布局、公共函数和算法，便于后续逐步接入扫频。

```text
main → BoostApp_Init → 控制初始化、外设初始化
     → BoostScheduler_Start → 启动时基与中断
     → BoostApp_BackgroundTask → SCI / DAC 后台服务

ADC ISR → Process_Valley_Samples → Control_Loop_Compute → PWM_Update
Timer1  → State_M
```

建议依次阅读 `boost_app.c → adc.c → control_sampling.c → control_algorithm.c → control_pwm.c`，再查 `control_config.c` 与 `control_state.c`。

## 扫频实现前需要处理的现状

- 当前 ADC 使用真实标定值，固定测试值只保留为注释。SEQ1 的 RESULT0–3 对应 `IL,Vout,Vin,Iout`，需在板上核对。
- 测量值先经过 `IIR_ALPHA = 0.001` 的一阶 IIR。后续需要区分控制反馈、波形显示与扫频测量信号，并明确是否计入滤波器响应；本轮保持滤波代码不变。
- 以 GPIO 测量 ISR 周期和执行时间，确认扫频采样频率与实际 PWM 更新时刻，再确定频率范围。
- `SlowP(p)` 在 Timer1 中被注释，`ShortOff()` 未接入调度；软件过流、过压、欠压与短路检查当前未周期执行。硬件 TZ1 路径仍保留。
- `PWM_Values_Init()` 中 `DeadTime = 0.2 μs`，对应写入 30 个 TBCLK；上板确认实际死区，本轮不调整。
- SMC 保留但不作为当前扫频基准，其外环时间基准及模型参数仍需核对。

## 后续扫频功能边界

以下均为待实现内容：

1. 测量模式及配置：功率级、电流环、电压环；定义各自的工作点、注入点、输入与输出信号。
2. 同步扰动与采集：在快速 ISR 内完成小信号注入和同步采集，保留占空比及参考值限幅，并标记限幅等无效测量。
3. 逐频调度：工作点稳定后再测量，每个频点分别等待稳定、积累数据、结束并进入下一频点；支持停止与故障退出。
4. 幅相提取：在 DSP 内同步解调或缓存后离线处理；具体算法、频率范围、点数、幅值和测量周期数另行确定。
5. 结果与绘图：输出频率、幅值、相位、模式、工作点和有效性；MATLAB 绘制 Bode 图，图中文字使用英文。

优先沿用现有快速 ISR、Timer1 和后台通信三个执行位置；扫频功能集中组织，避免继续增加只做转调的层级。当前不增加 SFRA 等依赖。

## 串口与现有 MATLAB 工具

`adc_isr()` 当前输出四列 CSV：`Vin,Vout,IL,u`，第四列是占空比命令，不是 `Iout`。`BoostSerialMonitor.m` 的默认第四通道仍标为 `Iout`，使用时需在通道设置中改成占空比名称和单位。该工具目前只用于波形观察，尚无扫频控制或 Bode 结果解析。

SCI 快照分频为 400 次控制调用，80 kHz 下请求率约 200 帧/s；后台忙时可能丢帧，没有逐点同步时间戳，不能直接作为扫频同步采集通道。

## 构建与验证

- CCS：`File > Import > CCS Projects` 导入本目录，使用 TI C2000 Compiler `22.6.1.LTS`，优先构建 `Debug`。
- `Debug/` 中已有 makefile 含旧工程绝对路径，迁移后先由 CCS 重新生成，再在 CCS 命令环境执行 `gmake -C Debug all`。
- `Release` 的包含路径和库选项与 `Debug` 不一致，使用前需单独核对，不能视为已验证配置。
- 无自动化测试框架。修改后至少检查 diff 并编译；扫频、控制或中断变更还需记录上板验证结果。

硬件检查从 PWM 禁用和限流供电开始，核对 ADC、160 kHz PWM、死区、Trip 关断、ISR 周期及运行余量，再验证工作点和小信号注入。实验记录应包含板卡版本、输入电压、负载、输出电压、控制模式、前馈状态及扫频配置。

## 文档分工

- `README.md`：项目状态、结构、扫频需求与使用入口。
- `CLAUDE.md` / `AGENTS.md`：面向代码助手的修改约束和当前实现摘要。
- `600w_boost_spec.md`：硬件基线，不随软件测量模式变化。
