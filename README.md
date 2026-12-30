<div align="center">

[![Gaggiuino](/images/GAGGIUINO_LOGO_transp.png)](https://gaggiuino.github.io/#/)
  
[![Compile Sketch](https://github.com/Zer0-bit/gaggiuino/actions/workflows/compile-sketch.yml/badge.svg)](https://github.com/Zer0-bit/gaggiuino/actions/workflows/compile-sketch.yml)
[![Discord Chat](https://img.shields.io/discord/890339612441063494)](https://discord.gg/eJTDJA3xfh "Join Discord Help Chat")
</div>



## Intro
**Gaggiuino started as an idea to improve an already capable coffee machine while keeping the machine appearance and button functionality as close as possible to the original. An important part is that no internal cables/connectors were modified; all the connections were made by creating splitters using the purchased spade connectors.**
***
**For install instructions head to the project [documentation](https://gaggiuino.github.io/#/) section.**

*For project related help join us on [discord](https://discord.gg/eJTDJA3xfh).*

</div>

## Smith Branch: Gaggia Classic V2

This repository is a hardware-specific Gaggiuino branch. It keeps the original
project as its base, but adds support for the Gaggia Classic V2 group head: a
mechanical spring/mushroom valve with no dedicated three-way solenoid. It is
not intended to be a drop-in replacement for every Gaggiuino hardware layout.

The V2 path is selected with `HAVE_GAGGIA_V2`. Its shared configuration is
tracked in [`extra_defines.ini`](extra_defines.ini), so the same build setup can
be used on another development machine.

### V2 Compatibility Model

- `G2VALVE_PRESSURE` is the measured mechanical opening pressure of the group
  valve. The branch default is `4.5f` bar. Measure the actual machine and set
  this value before relying on flow-based automation.
- Fill-basket and profile logic respect the mechanical valve threshold. The
  firmware also maintains a V2-specific idle boiler pressure so the spring
  valve starts from a repeatable condition.
- With `EXTRA_OPTIONS`, the HMI CoolDown setting can replace overheated boiler
  water while the machine is idle. Above the active brew target by 4 C, it
  briefly opens the valve and runs the pump, then lets the incoming water pull
  the boiler back toward brew temperature. It does not trigger merely because
  the boiler is warming toward its target.
- Pump volume is modeled in ml per pump click. Line frequency
  changes the number of clicks per second, not the calibrated volume per click.
  The pressure curve is fitted to the [CEME E5-60 pump data](https://www.cemegroup.com/solenoid-pump/e5-60);
  `pumpFlowAtZero` remains the machine calibration point.
- V2 defaults account for the 900 W heater, including separate boiler-model,
  PID, steam, and predictive-power settings.

### Predictive Weight on a Mushroom Valve

There are two distinct hydraulic phases: filling the boiler/group path, then
extracting after the mushroom valve opens. The V2 predictor keeps them
separate.

- Condition `1` is a stable hydraulic-resistance observation. It starts
  virtual shot counting at the observed fill-to-extraction transition; it does
  not apply `dose + 5 ml` a second time.
- Condition `3` is the robust fallback when no reliable resistance transition
  is observed. It starts once post-mushroom water exceeds `shot dose + 5 ml`.
- Water used to fill and pressurize the boiler before the mushroom valve opens
  is removed from V2 predictive-weight accounting.
- Pressure-dependent valve drop is retained for resistance validation, while
  the deterministic volume fallback is gated by the measured mechanical valve
  pressure. This keeps advanced profile transitions from delaying condition
  `3` merely because a high-flow phase changes the valve-drop estimate.

`EXTRA_PUCK_DATA` adds compact Brew Graph diagnostics for live machine tuning:
`Hxx%` is final heater duty, `Rxxxx` is resistance before flow starts, `Vxx` is
the detected post-mushroom start volume, and `N:Wxxx` shows the exit condition
and live post-mushroom water total. These are diagnostics, not a substitute for
a scale or a calibration measurement.

### Other Branch Extensions

- Smith-predictor PID control and predictive heater replay are not V2-only.
  They can also be enabled for Gaggia Classic V1/V3 and Rancilio Silvia builds.
- PID timing is synchronized to 50 Hz or 60 Hz mains operation.
- Compact Nextion flag transfer (`USE_NEXTION_FLAGS`) for constrained HMI RAM
  and serial bandwidth, plus additional puck and heater diagnostics.
- Flash-backed EEPROM emulation, legacy settings migration, and default-value
  recovery when saved settings are invalid.

### Smith Predictor and Predictive Heater Replay

`HAVE_PID` enables the Smith-predictor PI controller. `PREDICTIVE_POWER` adds
a learned, per-profile flow trace to the heater command. It records flow during
shots, updates each trace point with a four-part running average, stores the
trace with the profile, and replays it during the next matching profiled brew.
Each new measurement replaces one quarter of its stored point; it is not a
single-shot update or a whole-trace average. Manual brewing bypasses trace
replay; hot-water mode retains its full-power temperature limit.

When Brew Preheat is enabled, the firmware begins replaying the active
profile's learned flow-power trace before the pump starts. `Preheat` is this
advance time: it compensates for the delayed thermal response of the heater and
boiler, then the flow trace begins again from its first point at actual brew
start. It is not a general warmup timer. On a Gaggia V2, the practical balance
is typically around 12-14 seconds.

After each recording shot, save the profile from the HMI to persist the updated
flow trace. Until the profile is saved, the learned data is only in RAM and can
be lost on reload or reboot. With repeatable shots and converged flow data,
predictive heating can provide approximately 1-2 C brew-temperature stability;
it remains dependent on the boiler, sensor placement, heater, pump, and shot.
The shortcut is a long press on the lower-right `WATER LEVEL` area; it saves the
active profile and its recorded flow data.

At the end of a profiled shot, the Brew Graph shows the recorded-flow mismatch
as `E=nn%`. It turns yellow at 8% or higher, prompting the user to review the
shot and save the profile when the new trace is representative. This makes the
flow-error indicator a deliberate part of the learning workflow rather than an
unexplained warning.

The active HMI help page provides these starting points. They are suggested
model and controller values, not universal calibration values; tune them to the
actual machine. `b.Gain`, `b.TC`, and `b.Delay` are the Smith boiler-model
parameters as entered in the HMI. Preheat is the advance replay time, shown in
HMI seconds.

| Machine | b.Gain | b.TC | b.Delay | P | I | Heater power | Preheat |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Gaggia Classic V1/V3 | 42 | 2000 | 10 | 0.7 | 29 | 1200 W | 8 s |
| Gaggia Classic V2 | 31.5 | 3500 | 20 | 1.2 | 27 | 900 W | 14 s |
| Rancilio Silvia | 38 | 4800 | 28 | 1.1 | 19 | 1100 W | 18 s |

`HPWR` is the slow heater-PWM period and is adjustable from 600 to 5000 ms.
Firmware defaults can differ from these HMI help values, so treat the table as
a transparent starting reference rather than an automatic configuration.

### Building the V2 Configuration

The tracked configuration enables the V2, PID, predictive-power, extra-options,
and puck-data paths. The active environments are:

```text
lego-v2-stlink
lego-v2-stlink-pid-preheat
```

Both environments currently build the same firmware. The additional `INDEPENDENT_DIMMER` definition has no effect in the current source.

Build the normal V2 target with:

```sh
pio run -e lego-v2-stlink
```

Review `extra_defines.ini`, particularly `G2VALVE_PRESSURE`, before flashing.
This firmware controls mains-powered heating and pumping equipment; test every
new build with appropriate electrical safety precautions and independent
temperature, pressure, and volume checks.

### Editing Nextion HMI events

See the [Nextion editing workflow](lcd-hmi/HMI/README.md) for exporting pages,
applying event edits with `Text2Nextion.py`, and compiling the result in Nextion
Editor.

### Home screen zero-cross diagnostic

Uncomment `-DZERO_CROSS_LCD_DIAGNOSTIC` in the `lego-v2-stlink` environment in
`extra_defines.ini` and rebuild to enable this diagnostic. The top-left
`ZC 100/s` readout shows how many zero-cross
events PSM accepts per second, including when the pump is idle. If the detector
produces one accepted edge per half-cycle, expect about 100/s on 50 Hz mains or
120/s on 60 Hz mains.

On the tested Gaggia V2 controller, the Home screen reported 100 ZC/s.

Comment out the flag and rebuild to hide the readout. The diagnostic uses the
existing Nextion display firmware.
