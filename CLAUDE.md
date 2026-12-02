# CLAUDE.md

## 项目定位

`dah_boost_bode` 是基于 TMS320F28335 的 Boost Bode 扫频工程，支持功率级、单电流 PI 环和双 PI 电压环测量。MATLAB 下发频点、等待、请求采样并计算幅相，DSP 保留实时控制和保护，通过 SCI 分块发送原始整数样本。操作见 `README.md`，硬件参数以 `600w_boost_spec.md` 为准。

## 修改约束

- 默认中文交流；先理解代码再修改，保持原命名、编码和各文件换行方式，不扩大无关 diff。
- 不因改为扫频工程而调整 PWM、死区、标定、控制增益、保护阈值或启动输出行为。
- 不擅自删除保留模块、用户修改或恢复用户已删除的旧文档；不自动提交或推送。
- 沿用现有目录和函数接口，减少纯转调层；不引入未经要求的依赖或复杂框架。
- 新增嵌入式注释优先英文；MATLAB 图题、坐标轴、图例和图内文字使用英文。

## 当前入口与模块职责

- `main.c`：依次调用 `BoostApp_Init()`、`BoostScheduler_Start()`，循环执行后台任务。
- `APP/boost_app.c`：唯一静态 `BoostController` 对象及 `GetBoostHandle()`；直接顺序初始化控制参数和板级外设；保留 MCU/PIE 初始化辅助函数。
- `APP/APP_Libraries/boost_app.h`：应用接口和句柄声明，仅包含 `control_types.h`；使用控制函数的文件应包含对应接口头文件。
- `control_config.c`：模式、标定、PI/SMC 和前馈参数。
- `control_algorithm.c`：PI、SMC、前馈和快速控制运算。
- `control_sampling.c`：ADC 结果换算和 IIR。
- `control_pwm.c`：PWM 参数、占空比更新和启停。
- `control_state.c`：状态机、软启动及软件保护函数。
- `bode_sweep.c`：接收主机命令、实验许可、正弦注入和采样缓冲。
- `adc.c`：SEQ1 主路径为采样 → 控制计算 → PWM 更新；Timer1 每 5 ms 调用 `State_M()`。
- `function.h` 保留兼容聚合接口，当前中断模块直接包含所需接口。
- `timer0.c`、`mppt.c`、`exit.c` 未在当前启动流程启用；SCI 默认开启，DAC 默认关闭。

## 普通控制模式摘要

- 硬件：600 W，输入 30–60 V，输出目标 75 V，160 kHz，46 μH ±20%。完整电容规格见硬件文档。
- 默认双环 PI、软启动开启。输入电压前馈关闭，输出电流前馈开启，增益分别保留 1.0 和 0.5。
- 电流 PI：Kp=0.015、Ki=75；电压 PI：Kp=0.01、Ki=25，输出限幅 0–14 A；占空比 0.1–0.7。
- `Init → Wait（约 1.5 s）→ Rise → Run`；Rise 自动使能 PWM，电压参考 60→75 V，步长 0.015 V/5 ms。Err 关闭 PWM。
- SOCA 每 PWM 周期触发 SEQ1；`INT_MOD_SEQ1=1`，控制调用静态估计约 80 kHz，`pwm.Ts=12.5 μs`，必须 GPIO 实测。SEQ2 的 PWM 触发关闭。
- 有效采样使用真实标定值，固定测试赋值仅为注释。RESULT0–3 为 IL、Vout、Vin、Iout，IIR 系数 0.001。
- IL 当前标定为 `13.328*x-0.0632`；Vout 为 `39.749*x-0.1848`；Vin 为 `25.151*x-0.3459`；Iout 为 `4.9667*x-0.0147`，x 是 ADC 电压。
- `PWM_Values_Init()` 设置死区 0.2 μs，即 DBRED/DBFED 写入 30 个 TBCLK；实际波形需上板核对。
- 输入前馈使用 VRef 倒数缓存；输出前馈每次有效调用保留 `/Vin`，约 50 ms 渐入，失效清零后重新渐入。
- Timer1 的 `SlowP(p)` 被注释，`ShortOff()` 未被调度，普通模式软件保护未周期执行。
- SCI 115200 baud，快照分频 400，当前 CSV 为 `Vin,Vout,IL,u`。MATLAB 默认第四列标签仍是 Iout，使用时需修改通道设置。

## 扫频行为

- CCS 在时基启动前设置 `Bode_EnableOnBoot`。GPIO12 复用为低有效 TZ1，`Bode_Arm` 和 MATLAB `START` 共同许可原软启动。工作点稳定后 DSP 回 READY，切换模式或工作点需关断后复位。
- MATLAB 生成频率表并用 `SET_FREQ`、`CAPTURE` 逐点操作。SEQ1 保留真实控制调用率，扰动相位每拍推进，采样窗内按指定间隔将整数样本写入固定缓冲。DSP 不做 I/Q 或幅相计算。
- SCI 帧处理集中在 `sci.c`，115200 baud，采满后分块发。CRC、序号和状态用于拒绝损坏数据。MATLAB 保存原始和拟合结果。
- STOP、接收错误或 2 s 保活超时撤销扰动。撤销本地许可、实验越限或 TZ 故障关断 PWM。采样对齐和 ISR 时序需上板测量。

## 构建与验证

CCS 项目使用 TI C2000 Compiler `22.6.1.LTS`、FPU32、COFF。设备源文件与链接文件在 `DSP2833x_Librsries/`，公共及设备头文件与浮点库在 `Libraries/`。时间关键函数保留 `.TI.ramfunc`，Flash 拷贝在 `boost_app.c`。

`Debug/` 是生成输出，现有 makefile 含旧工程绝对路径，需 CCS 重新生成后构建，不手工修补。优先 Debug；Release 的包含路径和库配置需单独核对。验证以实际执行结果为准，不能将静态检查或单文件编译称为完整构建或硬件验证。

控制、ADC、PWM、中断、前馈和后续扫频行为变化时，同步更新 `README.md`、`CLAUDE.md` 和 `AGENTS.md`。上板检查先禁用 PWM、限流供电，再核对采样、死区、Trip、时序和工作点；记录实际输入、负载和测量配置。
