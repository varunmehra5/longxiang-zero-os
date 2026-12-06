# Longxiang Zero-OS

Clean-room, zero-float bare-metal C11 firmware for salvaged **Longxiang V1.8 (`龍祥_V1.8`)** split hoverboard slave boards (**MindMotion MM32SPIN05PF**, 72 MHz crystal-less ARM Cortex-M0, 32 KB Flash, 4 KB SRAM) driving a 27S/30P (15 pole-pair) Wye-wound BLDC hub motor with an onboard 6-axis IMU.

Built from scratch with zero vendor SDK blobs, zero Keil dependencies, and zero floating-point helpers — fitting a 15.625 kHz Q15 FOC engine, sensorless nonlinear flux observer, auto R/L/Ke dyno, 390.625 Hz Q15 Mahony quaternion AHRS, virtual steel torsion spring, 15-detent haptic crown, minimum-jerk S-curve robot-arm trajectories, and copper-coil audio chimes into **18,712 bytes of Flash and 792 bytes of SRAM**.

> **Live silicon status:** Flashed, brought up, and tested live on real Longxiang V1.8 Board B silicon over ST-Link V2 (`pyocd`) at 12 V single-supply and 24 V bus — including live IMU AHRS (`-0.06°` pitch / `-0.17°` roll vs raw gravity `atan2`), automatic 6-sector Hall alignment (`±2°`), copper-coil startup melodies (zero speaker), C2 minimum-jerk S-curve robot-arm swings (`0.0°` home repeatability), 30° snap-indexing with Taptic lock chirps, and live virtual steel torsion spring.

## Standing on Community Shoulders

Flashing and running custom firmware on Gen2 MM32 hoverboard boards builds directly on years of community groundwork — huge credit to:
- [RoboDurden/Hoverboard-Firmware-Hack-Gen2.x](https://github.com/RoboDurden/Hoverboard-Firmware-Hack-Gen2.x)
- [AILIFE-4798/Hoverboard-Firmware-Hack-Gen2.x-MM32](https://github.com/AILIFE-4798/Hoverboard-Firmware-Hack-Gen2.x-MM32)
- [trondin/MM32SPIN05_Hoberboard_hack](https://github.com/trondin/MM32SPIN05_Hoberboard_hack)
- [EFeru/hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC)

What this repo adds is a 100% clean-room C11 bare-metal rewrite (no vendor HAL blobs, zero soft-float), full hardware mapping of the undocumented **Longxiang V1.8** slave board (including its `0xA8` ICM-20948 Bank-0 clone IMU and op-amp boot quirks), a 4-gate zero-trust host digital-twin & fault-injection CI harness, and live QDD-style haptic / S-curve / acoustic-coil modes switchable over SWD with zero re-flashing.

## Hardware Map: Longxiang V1.8 Slave Board (`龍祥_V1.8` Board B)

Verified directly on live silicon via read-only peripheral dumps (`docs/periph_dump_longxiang_v18.txt`), multimeter probing, and live running telemetry:

| Subsystem | Pins / Peripheral | Live-Verified Silicon Details |
| :--- | :--- | :--- |
| **MCU** | MindMotion `MM32SPIN05PF` (LQFP48) | 72 MHz internal `HSI72` (measured `71.981 MHz`, `-0.03%`, no crystal), 32 KB Flash, 4 KB SRAM |
| **3-Phase Bridge** | `PA8/9/10` (`HIN`), `PB13/14/15` (`LIN#`) | 3× `EG2131` gate drivers (`10–20 V` VCC, active-HIGH `HIN`, active-LOW `LIN#`), `TIM1` 15,625 Hz center-aligned, 833.3 ns dead-time (`DTG=0x3C`) |
| **HW Overcurrent** | `PB12` (`EXTI12` falling edge) | Priority 1 ISR directly clears `TIM1->BDTR.MOE` in hardware before latching sticky `PE_FAULT_OCP_HW` |
| **Hall Sensors** | `PB11`, `PC14`, `PA1` | Live Gray-code forward cycle: `3 -> 2 -> 6 -> 4 -> 5 -> 1 -> 3` (`90` steps = `360°` mechanical on 15pp hub) |
| **Analog / Shunts** | `ADC1 CH4..CH8` (`PA4, PA5, PA6, PA7, PB0`) | `PA4` VBUS divider `30.30:1` (`24.414 mV/LSB`, `6250 Q8`); `PA6` DC shunt; `PA7/PB0` phase shunts |
| **Onboard IMU** | `PB6/PB7` (bit-banged open-drain I2C) | `0x68` **ICM-20948 Bank-0 clone** (`WHO_AM_I = 0xA8` @ `0x00`, BE burst `0x2D..0x3A`), needs unconditional 9-clock recovery + Bank-0 select on SWD reset |
| **4-Pin `通信` Plug** | Pin 1=`15V IN`, Pin 2=`PA2 TX`, Pin 3=`PA3 RX`, Pin 4=`GND` | Inter-board umbilical (`115.2k` 3.3 V UART2 DMA1_CH4). Ready for direct plug-and-play ESP32-C3 Wi-Fi/BLE bridge |

### Critical Real-Silicon Bring-Up Quirks (Save Yourself Hours!)

1. **Slave Board B has NO onboard 36V->15V buck:** Thick Red/Black ONLY feeds the 6 MOSFET drains and the `PA4` VBUS divider. The three `EG2131` gate drivers, `U11` (5 V reg), and `U2` (3.3 V reg) stay dead at `0 V` until `12–15 V` is applied to **4-pin white `通信` plug Pin 1** (leftmost pin closest to the black Hall wire, square pad `TX1` on the back; Pin 4 closest to `U11` / `100uF 35V` cap is `GND`). Never feed `24 V` straight into Pin 1 (`EG2131` and MOSFET `Vgs` max out at `20 V`). For single-supply 12 V bench testing, jump `+12 V` to both thick Red and Pin 1 (and unplug ST-Link `3.3 V` Hole 1 so two 3.3 V regulators never fight!).
2. **50 ms cold-boot 5 V op-amp settle:** On cold 12 V power-on, `PA7` and `PB0` start pegged at `4075` counts for ~50 ms before settling to `~2850`. `main.c` waits 128 ms (2,000 ADC cycles) with `MOE = 0` before shunt zero calibration.
3. **`MOE = 0 -> 1` op-amp common-mode shift:** With `MOE = 0` (low-side FETs open), `PA7/PB0` sit near `2850`. The instant `MOE = 1` switches the low-side FETs through the shunts, the op-amp bias shifts down by `~820` counts to true mid-rail (`~2030 ≈ 2048` = `1.65 V`).

## Architecture & File Layout

```text
longxiang-zero-os/
├── Makefile                            # Cortex-M0 bare-metal build (-Os -Wall -Wextra -Werror)
├── linker.ld                           # 32 KB Flash, 4 KB SRAM, hard 1 KB stack guard ASSERT
├── LICENSE                             # MIT License
├── docs/
│   └── periph_dump_longxiang_v18.txt   # Read-only silicon register dump verified by Gate 2
├── include/
│   ├── mm32spin05_regs.h               # Silicon-verified MM32 register map + _Static_assert offsets
│   ├── board_longxiang_v18.h           # Pinout, EG2131 polarities, UART2 binary protocol, HAL API
│   └── physics_engine.h                # Pure fixed-point C11 physics engine contract (432 B state)
├── src/
│   ├── startup.c                       # 48-entry vector table + fail-safe MOE=0 fault handlers
│   ├── hal_clock_pwm_adc.c             # 72 MHz HSI72, TIM1/2/14, ADC1 CH4..8, Prio-1 PB12 OCP
│   ├── hal_imu_uart.c                  # Bit-banged I2C + 9-clock recovery + ICM-20948 clone + DMA UART2
│   ├── main.c                          # Cold-boot settle, ISRs, UART2 FIFO, and zero-reflash live modes
│   ├── foc_q15.c                       # Q15 sin/cos/atan2/isqrt, Clarke/Park, decoupled dq PI, SVPWM
│   ├── flux_observer.c                 # Faraday + Lyapunov nonlinear flux observer + Hall interpolation
│   ├── imu_ahrs_q15.c                  # 390.625 Hz Q24/Q14 Mahony SO(3) quaternion AHRS
│   └── modes_delusional.c              # 5-mode controller + sticky safety state machine
├── sim/
│   ├── test_digital_twin.c             # Closed-loop 27S/30P motor + pendulum digital twin (Gate 3)
│   ├── test_planted_faults.c           # Murphy's Law planted-fault suite (Gate 4)
│   └── run_verify.sh                   # One-command on-disk verification harness (Gates 1..4)
└── tools/
    ├── live_bench.py                   # Non-intrusive SWD telemetry, clock, IMU & GPIO pin probe
    └── zero_demo.py                    # Zero-reflash SWD runner (cal, chime, knob, spring, arm, showreel, tilt)
```

## Build, Verify & Flash

### 1. On-Disk Build & 4-Gate Zero-Trust Verification (No Hardware Needed)

Requires `arm-none-eabi-gcc`, `cc`, and `python3`:

```bash
bash sim/run_verify.sh
```

Verified numbers from `sim/run_verify.sh`:

| Gate | Metric | Verified Result | Gate Limit |
| :--- | :--- | :--- | :--- |
| **Gate 1 (ARM Build)** | Flash (`.text + .rodata + .data`) | **18,712 B** (57.1% of 32 KB) | `<= 24,576 B` |
| **Gate 1 (ARM Build)** | SRAM (`.data + .bss`) | **792 B** (19.3% of 4 KB) | `<= 2,560 B` |
| **Gate 1 (Objdump)** | Soft-float & 64-bit div helpers | **0** / **0** + atomic `hal_pwm_arm` & AN321 barriers | `0` |
| **Gate 2 (Silicon Regs)** | Register & vector table cross-check | **16/16** bases + `TIM1/ADC1/UART2/DMA/EXTI` match `docs/periph_dump_longxiang_v18.txt` | Exact match |
| **Gate 3 (Digital Twin)** | Auto-ID (`R`, `L`, `Ke`) | `R` 1.14% err, `L` 0.89% err, `Ke` 2.40% err in 0.312 s | `<= 12%` |
| **Gate 3 (Digital Twin)** | Sensorless Flux Observer (208 RPM) | **0.92 deg** RMS angle error (peak 0.99 deg) | `<= 10.0 deg` |
| **Gate 3 (Digital Twin)** | Haptic Spring & 12-Detent Knob | **0.000 deg** / **0.008 deg** final error | `<= 2.0 deg` |
| **Gate 3 (Digital Twin)** | Reaction-Wheel Balance (±10 deg tilt) | Settled in **0.242 s**, final `+0.12 deg`, AHRS err `0.39 deg` | `< 2.0 s`, `<= 1.0 deg` |
| **Gate 4 (Murphy's Law)** | OCP, VBUS OV/UV, regen clamp, Hall disconnect, IMU freeze | **All 6 fault classes** latch sticky `MOE = 0` until explicit clear | Non-auto-clearing |

### 2. Flash to Board B via ST-Link V2 + `pyocd`

> **Warning:** Erasing stock firmware on a read-protected hoverboard MCU permanently wipes the factory firmware. Keep one board untouched as backup, always secure/brace the hub axle before commanding torque, and unplug ST-Link `3.3 V` whenever the board is powered via `通信` Pin 1 (`12–15 V`).

```bash
pyocd pack install mm32spin05pf
pyocd flash -t mm32spin05pf build/longxiang_zero.elf
```

### 3. Live Zero-Reflash Modes (`tools/zero_demo.py`)

Boots strictly safe (`MOE = 0`, zero motion, zero sound). Switch modes live over SWD with zero re-flashing:

```bash
python3 tools/zero_demo.py status      # VBUS, MOE, Hall LUT, shunt peak, OCP & faults
python3 tools/zero_demo.py cal         # 2.8s CW+CCW auto Hall sector alignment (+/-2 deg)
python3 tools/zero_demo.py chime       # Pure d-axis 4-note rising chord from copper coils (no speaker)
python3 tools/zero_demo.py arm         # 9.5s C2 minimum-jerk S-curve (+90 -> -90 -> 0.0 deg)
python3 tools/zero_demo.py spring      # 20s Virtual Steel Torsion Spring (twist & release)
python3 tools/zero_demo.py knob        # 20s 15-Detent Haptic Crown + acoustic Taptic clicks
python3 tools/zero_demo.py tilt        # 20s Onboard-IMU tilt throttle
python3 tools/zero_demo.py showreel    # 16.3s QDD Actuator Showreel (chime -> glide -> snaps -> whips)
python3 tools/zero_demo.py stop        # Instant MOE=0 disarm
```
