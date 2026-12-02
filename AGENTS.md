# Repository Guidelines

## Project Structure & Module Organization

This repository is a Code Composer Studio (CCS) project being prepared for TMS320F28335 Boost Bode sweeps. The intended measurements are duty-to-Vout/IL power-stage response and current/voltage loop gain, with selectable measurement modes. Sweep injection, acquisition, amplitude/phase extraction, and mode switching are not implemented yet; the firmware still runs the inherited Boost controller. `main.c` owns system startup and the foreground loop. Application peripherals and control logic live in `APP/` (`adc.c`, `epwm.c`, `mppt.c`, timers, LED, and helper functions), with public declarations in `APP/APP_Libraries/`. Device-support sources, linker command files, assembly startup code, and `IQmath.lib` are under `DSP2833x_Librsries/`. CCS metadata is stored in `.project`, `.cproject`, and `.ccsproject`; the target connection is defined by `targetConfigs/TMS320F28335.ccxml`. TI common/device headers and floating-point libraries are under `Libraries/`. Treat `Debug/` as generated build output. `BoostApp_Init()` directly sequences control and board setup; ISR modules include `boost_app.h` for the shared handle and specific control headers for functions. Keep `function.h` only as a compatibility aggregate; avoid adding pass-through initialization layers.

## Hardware Baseline

Treat `600w_boost_spec.md` as the authoritative power-stage specification. The hardware baseline is:

- Synchronous-rectification Boost converter rated at 600 W.
- Input range: 30-60 V; regulated output: 75 V.
- Switching frequency: 160 kHz.
- Inductor: 46 uH +/-20%.
- Input capacitance: two 220 uF through-hole electrolytics, two 33 uF SMD electrolytics, and two 2.2 uF 1206 ceramics.
- Output capacitance: four 220 uF through-hole electrolytics, two 33 uF SMD electrolytics, four 4.7 uF 1206 ceramics, and one 100 nF 1206 ceramic.

Do not change PWM frequency, voltage targets, current limits, dead time, ADC calibration, protection thresholds, or controller gains without checking them against this baseline and the actual board. Keep hardware specifications distinct from the currently selected firmware mode.

## Current Firmware Snapshot

The current `Control_Init()` selection is dual-loop control with a PI voltage outer loop, a PI current inner loop, soft start enabled, output-current feedforward enabled, and input-voltage feedforward disabled. The voltage reference ramps from 60 V to 75 V before entering `Run`.

- Input-voltage feedforward: `Duty_FF = VinFF_Gain * (1 - Vin / V_Ref)`; the ISR uses cached `VRef_Inv` to replace the division with multiplication.
- Output-current feedforward: its full target is `IoutFF_Gain * V_Ref * Iout / Vin`; the applied `IRef_FF` ramps from 0 to the target over about 50 ms using an add-and-multiply coefficient and has no independent divider.
- Input-voltage feedforward still has no blend. Invalidating either feedforward path clears it immediately; output-current feedforward ramps up again from zero when it next becomes valid.
- ePWM SOCA triggers SEQ1 once per 160 kHz PWM period, but `INT_MOD_SEQ1=1` requests an ADC interrupt after every two sequences. The control-call rate is therefore statically estimated at about 80 kHz and must be verified with GPIO timing.
- The active SEQ1 processing path currently uses the calibrated `IL`, `Vout`, `Vin`, and `Iout` assignments; the former fixed test values remain commented out. Verify the actual ADC assignments and calibration on the board before closed-loop power tests.

Keep this snapshot synchronized with `README.md` and `CLAUDE.md` whenever control, ADC, feedforward, or sweep behavior changes. Do not recreate deleted legacy guides solely to satisfy old links.

## Bode Sweep Development Scope

- Keep measurement selection separate from the existing open-loop/single-loop/dual-loop `CtrlMode`. Define injection points and measured signals independently for power-stage, current-loop, and voltage-loop measurements. Reference-to-output response is not automatically loop gain.
- Sweep frequency range, amplitude, points, settling/measurement cycles, and extraction method are still to be defined. Reuse the ADC ISR, Timer1, and background services without adding unnecessary wrapper layers or dependencies.
- Current ADC values pass through `IIR_ALPHA=0.001`; define a suitable measurement signal path before implementing sweeps. Do not silently alter existing feedback filtering.
- Current SCI CSV is `Vin,Vout,IL,u`, with snapshot divider 400 at 115200 baud. The MATLAB monitor still defaults to an Iout label for channel 4; adjust its channel settings for use. Ordinary asynchronous telemetry is not a sweep acquisition channel.
- Current PI parameters are I: Kp=0.015, Ki=75; V: Kp=0.01, Ki=25, output 0-14 A. Active IL calibration is `13.328*x-0.0632`. `PWM_Values_Init()` writes 0.2 us dead time (30 TBCLK ticks). Treat these as source values requiring board verification, not validated sweep settings.
- `SlowP()` is commented out in Timer1 and `ShortOff()` is not scheduled. Software protection is not periodically active. Startup still automatically enables PWM in Rise after Wait; there is no sweep arming state yet.

## Build, Test, and Development Commands

- Import the repository in CCS with **File > Import > CCS Projects**, select the `Debug` or `Release` configuration, then use **Project > Build Project**.
- `gmake -C Debug all` builds from a CCS-enabled command prompt using the generated makefiles.
- `gmake -C Debug clean` removes generated Debug artifacts.

The project expects TI C2000 Compiler `22.6.1.LTS`. Generated makefiles currently contain old-project absolute paths, so regenerate them through CCS after moving the repository; do not hand-edit files under `Debug/`. Prefer Debug; Release include paths and libraries require separate verification.

## Coding Style & Naming Conventions

Follow the existing embedded-C style: four-space indentation, braces on the next line for functions, and one hardware responsibility per module. Preserve established names and TI types such as `Uint16`. Public peripheral APIs use module-oriented names (`ADC_Init`, `EPWM1_Init`); internal state should remain `static` where possible. Match each new `APP/foo.c` with `APP/APP_Libraries/foo.h` and an uppercase include guard. Keep register writes localized and pair protected-register access with `EALLOW`/`EDIS`. Avoid broad formatting changes. For control fields, follow the existing signal/property underscore style such as `Vout_Gain`, `VinFF_Gain`, `Duty_FF`, and `IRef_Feedback`. Preserve the surrounding comment language; new control and feedforward comments should be clear Chinese unless the user requests otherwise.

## Testing Guidelines

No automated test framework or coverage target is present. At minimum, build without new compiler or linker diagnostics. For control, ADC, PWM, timer, interrupt, or feedforward changes, load the `.out` file through CCS and document bench checks: target revision, the applied input within the 30-60 V range, observed 160 kHz PWM frequency and duty cycle, measured ADC ISR/control-call frequency, 75 V output target where applicable, actual ADC readings, feedforward components, and trip-zone behavior. Confirm that fixed SEQ1 test overrides have been removed before closed-loop hardware testing. Begin with PWM output disabled and current-limited power; do not start a 600 W test until sensing, dead time, protection paths, and ISR timing have been verified at low energy.

## Commit & Pull Request Guidelines

Use concise imperative commits, for example `Fix EPWM SOCB trigger selection`. Keep commits scoped to one behavior. Pull requests should describe the control or peripheral impact, list changed modules, include build and hardware-test results, and call out modifications to linker, target, register, interrupt, ADC, PWM, or feedforward configuration. Attach scope captures or CCS screenshots when waveform or timing behavior changes.
