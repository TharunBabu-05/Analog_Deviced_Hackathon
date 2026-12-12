<h1 align="center" id="max32690-learning-and-scara-motion-projects">MAX32690 Learning and SCARA Motion Projects</h1>

<div align="center">
<img src=".github/assets/max32690-banner.svg" alt="MAX32690 Learning Lab animated banner" width="100%">
</div>

<div align="center">

[![CFS](https://img.shields.io/badge/CodeFusion%20Studio-2.3.0-00AEEF?style=for-the-badge&logo=visual-studio-code&logoColor=white)](https://www.analog.com/en/design-center/evaluation-hardware-and-software/software/software-modules/codefusion-studio.html)
[![Zephyr](https://img.shields.io/badge/Zephyr-4.3.0-785EF0?style=for-the-badge)](https://docs.zephyrproject.org/)
[![MSDK](https://img.shields.io/badge/Analog%20Devices-MSDK-C724B1?style=for-the-badge)](https://analogdevicesinc.github.io/msdk/USERGUIDE/)
[![Target](https://img.shields.io/badge/Target-MAX32690EVKIT-FF6B6B?style=for-the-badge)](https://www.analog.com/en/resources/evaluation-hardware-and-software/evaluation-boards-kits/max32690evkit.html)

<br>

![Status](https://img.shields.io/badge/Modules-15-22C55E?style=flat-square)
![Verified](https://img.shields.io/badge/Verified_on_Board-LED%20%7C%20Button%20%7C%20Shell%20%7C%20PWM%20%7C%20TFT%20%7C%20BLE-22C55E?style=flat-square)
![Safety](https://img.shields.io/badge/Mechanics-Calibration%20Required-F59E0B?style=flat-square)

</div>

<div align="center">

| [⚡ Quick Start](#building) | [🧭 Modules](#workspace-map) | [🔌 Pin Map](#hardware-wiring-notes) | [🎮 Demo Gallery](#animated-demo-gallery) | [🛡️ Safety](#key-technical-lessons) |
|:---:|:---:|:---:|:---:|:---:|

</div>

<br>

This repository is a vibrant, hands-on learning portfolio for the **Analog Devices MAX32690EVKIT**, **CodeFusion Studio 2.3.0**, **Zephyr 4.3.0**, and the **Analog Devices MSDK/Cordio stack**.

It contains step-by-step firmware modules, Bluetooth demonstrations, display experiments, stepper-motor tests, and early SCARA/dosa-motion prototypes. The projects are kept as separate workspaces instead of being merged into one application so each module can be demonstrated, built, flashed, and explained independently.

> **Safety notice:** Several directories are mechanical-motion experiments or calibration prototypes. They do not have a complete emergency-stop, homing, encoder, force, or collision system. Do not run stepper or SCARA motion with people, loose clothing, jewelry, hot batter, or unattended hardware in the work area. Disconnect the mechanism and use an independent emergency stop while testing.

<details open>
<summary><strong>📚 Table of Contents</strong></summary>

- [Repository at a Glance](#repository-at-a-glance)
- [Hardware Platform](#hardware-platform)
- [Animated System Map](#animated-system-map)
- [Workspace Map](#workspace-map)
- [Project Details](#project-details)
- [Animated Demo Gallery](#animated-demo-gallery)
- [Board-Proof Media](#board-proof-media)
- [Hardware Wiring Notes](#hardware-wiring-notes)
- [Development Environment](#development-environment)
- [Building](#building)
- [Flashing and Debugging](#flashing-and-debugging)
- [BLE Verification](#ble-verification)
- [Key Technical Lessons](#key-technical-lessons)
- [Creating a New Module](#creating-a-new-module)
- [SCARA and Dosa Motion Files](#scara-and-dosa-motion-files)
- [Repository Maintenance](#repository-maintenance)

</details>

---

## Repository At a Glance

| Area | Technology | Status | Verified result |
|---|---|---|---|
| LED, button, UART shell, timer PWM | Zephyr | Complete | LEDs, button, shell, and PWM verified |
| Joystick ADC | Zephyr | Paused for hardware | Compiles; resistors pending |
| TFT Dino game | Zephyr | Complete | Verified upright and smooth on board |
| BLE LED control | MSDK + Cordio | Complete | Verified with nRF Connect |
| BLE Dino game | MSDK + Cordio | Built | Board verification pending |
| One-axis TMC2209 stepper | Zephyr | Built | Board verification pending |
| MSDK stepper motor test | MSDK | Complete | Motor rotation verified |
| SCARA/TFT and three-motor experiments | Zephyr/MSDK | Experimental | Calibration and mechanical validation required |
| Dosa spiral and relay prototypes | MSDK | Experimental | Motion intentionally locked until calibration |

<div align="center">

| <img src="https://readme-typing-svg.demolab.com?font=Fira+Code&weight=700&size=22&pause=1200&color=22D3EE&center=true&vCenter=true&width=260&lines=120+MHz+Cortex-M4F" alt="Typing: Cortex M4F"> | <img src="https://readme-typing-svg.demolab.com?font=Fira+Code&weight=700&size=22&pause=1200&color=A78BFA&center=true&vCenter=true&width=260&lines=768+KB+SRAM" alt="Typing: SRAM"> | <img src="https://readme-typing-svg.demolab.com?font=Fira+Code&weight=700&size=22&pause=1200&color=34D399&center=true&vCenter=true&width=260&lines=115200+UART" alt="Typing: UART"> |
|:---:|:---:|:---:|
| Red + Green LEDs | TFT + GPIO | BLE + Cordio |

</div>

---

## Hardware Platform

### MAX32690 Evaluation Kit

- MCU: **Analog Devices MAX32690**
- Core: **Cortex-M4F @ 120 MHz (IPO)**
- Board: **MAX32690EVKIT_V1 / EvKit_V1**
- Target: `max32690evkit/max32690/m4`
- RISC-V core: unused
- Development environment: **CodeFusion Studio 2.3.0**
- Zephyr version: **4.3.0**
- Console: **UART2**
- UART parameters: **115200 baud, 8-N-1**
- Typical Windows serial port: **COM12**
- Flash code partition: **3008 KB at 0x10000000**
- Coredump partition: **64 KB at 0x102F0000**
- SRAM: **768 KB**

### On-board Interfaces

| Interface | Port / pin | Notes |
|---|---|---|
| D1 red LED | P0.14 | Active-low; Devicetree alias `led0`, label `red_led` |
| D2 green LED | P2.12 | Active-low; label `green_led` |
| SW2 / push button | P4.0 | Active-low with pull-up; label `pb0`, `INPUT_KEY_0` |
| UART2 RX | P1.9 | Console receive |
| UART2 TX | P1.10 | Console transmit |
| TFT CLK | P2.25 | Bit-banged ST7735 3-wire SPI |
| TFT MOSI | P2.24 | Bit-banged ST7735 3-wire SPI |
| TFT CS | P2.11 | Bit-banged ST7735 3-wire SPI |
| Joystick VRX | JH6 `0` / P3.0 / AIN0 | External divider recommended |
| Joystick VRY | JH6 `1` / P3.1 / AIN1 | External divider recommended |
| Joystick SW | P2.0 | Active-low pull-up |

---

## Animated System Map

<div align="center">

<img src=".github/assets/system-map.svg" alt="MAX32690 software and hardware system map" width="92%">

</div>

```mermaid
flowchart LR
    A[Zephyr Workspace] --> C{MAX32690}
    B[MSDK / Cordio Workspace] --> C
    C --> D[GPIO<br/>LEDs + Button]
    C --> E[Timer + ADC]
    C --> F[UART2<br/>115200]
    C --> G[TFT]
    C --> H[BLE Radio]
    C --> I[TMC2209]
    D --> J[Hands-on Proof]
    E --> J
    F --> J
    G --> J
    H --> J
    I --> J
```

---

## Workspace Map

### Numbered learning modules

| # | Folder | Framework | Purpose | Status |
|---:|---|---|---|---|
| 01 | [`blink_led`](./blink_led/) | Zephyr | Alternate D1/D2 blinking | Verified |
| 02 | [`02_button_input`](./02_button_input/) | Zephyr | GPIO interrupt and complete-button-press handling | Verified |
| 03 | [`03_uart_shell`](./03_uart_shell/) | Zephyr | UART shell for LED, button, and board commands | Verified |
| 04 | [`04_pwm_fade`](./04_pwm_fade/) | Zephyr | Software timer-interrupt PWM fade | Verified |
| 05 | [`05_adc_joystick`](./05_adc_joystick/) | Zephyr | Two-axis joystick ADC and switch | Compiles; paused |
| 06 | I2C/SPI sensor module | Not added | Future planned module | Planned |
| 07 | Watchdog/RTC/low power | Not added | Future planned module | Planned |
| 08 | Threads and IPC | Not added | Future planned module | Planned |
| 09 | [`09_ble_led`](./09_ble_led/) | MSDK + Cordio | BLE LED control | Verified |
| 10 | RISC-V second core | Not added | Future multi-core module | Planned |
| 11 | [`11_tft_dino_game`](./11_tft_dino_game/) | Zephyr | TFT Dino game | Verified |
| 12 | [`12_ble_dino_game`](./12_ble_dino_game/) | MSDK + Cordio | BLE-controlled Dino game | Builds; board verification pending |
| 13 | [`13_single_axis_stepper`](./13_single_axis_stepper/) | Zephyr | One TMC2209 axis with shell and timer profile | Compiles; board verification pending |
| 14 | [`14_msdk_stepper_test`](./14_msdk_stepper_test/) | MSDK | Verified MSDK stepper motor test | Motor verified |
| 15 | [`15_msdk_dosa_spiral`](./15_msdk_dosa_spiral/) | MSDK | Motion-locked three-axis dosa spiral prototype | Experimental |

### Other workspace and experiment folders

| Folder | Purpose |
|---|---|
| [`blink-2`](./blink-2/) | Alternate or earlier Zephyr blink workspace |
| [`blink_led_nov`](./blink_led_nov/) | Earlier November blink experiment |
| [`circle`](./circle/) | MSDK two-axis/SCARA circle experiments |
| [`loopback_SPI`](./loopback_SPI/) | MSDK SPI0 loopback demonstration |
| [`relay`](./relay/) | Relay, three-motor, TFT, circle, and spiral experiments |
| [`3motors_with_tft`](./3motors_with_tft/) | Three-motor plus TFT Zephyr experiment |
| [`spiral_motor`](./spiral_motor/) | Earlier MSDK SCARA spiral-motion workspace |
| [`14_msdk_stepper_test_`](./14_msdk_stepper_test_/) | Copy/variant of the stepper test and SCARA experiments |

Some folders contain build outputs, repeated backups, PDFs, generated HTML, screen captures, videos, and duplicate development stages. The source folders named in the tables are the primary starting points.

---

<div align="center">

<img src=".github/assets/learning-path.svg" alt="MAX32690 learning path infographic" width="92%">

<img src=".github/assets/learning-pulse.gif" alt="Animated MAX32690 learning workflow" width="92%">

</div>

---

## Project Details

### 01 - Blink LED

The basic Zephyr GPIO test alternates D1 red and D2 green every 500 ms.

- Uses `gpio_dt_spec`
- Uses the `red_led` and `green_led` Devicetree labels
- Prints the LED state to the console
- Demonstrates board boot and Zephyr GPIO configuration

Primary source: [`blink_led/m4/src/main.c`](./blink_led/m4/src/main.c)

### 02 - Button Input

The button module reacts to P4.0 without counting bounce edges or press/release edges as two separate presses.

- GPIO interrupt signals a semaphore
- Main thread waits for release
- 50 ms release debounce
- Cycles through red, green, both, and off
- Avoids `printf` inside the ISR

Primary source: [`02_button_input/m4/src/main.c`](./02_button_input/m4/src/main.c)

### 03 - UART Shell

The UART shell exposes board and LED control through COM12.

Example commands:

```text
led on red
led off green
led toggle both
led blink red 250
led stop
led status
button
board
help
```

Primary source: [`03_uart_shell/m4/src/main.c`](./03_uart_shell/m4/src/main.c)

<div align="center">

<img src=".github/assets/uart-shell-loop.gif" alt="Animated UART LED shell example" width="78%">

</div>

### 04 - Timer-Interrupt PWM Fade

This module implements PWM in a software phase counter driven by Timer 1.

- 100 us interrupt tick
- 50 PWM levels
- 200 Hz PWM period
- 20 ms fade step
- 50-step cross-fade
- Re-arms the relative counter alarm inside the callback

The on-board LEDs are not suitable for direct hardware-Timer PWM because the available timer pin/output combinations do not provide the required PWM behavior. The software interrupt implementation is used instead.

Primary source: [`04_pwm_fade/m4/src/main.c`](./04_pwm_fade/m4/src/main.c)

### 05 - ADC Joystick

The joystick module reads VRX and VRY through JH6, with P2.0 used as the switch.

- 12-bit SAR ADC
- 1.25 V internal ADC reference
- 20 kΩ / 10 kΩ resistor divider
- VRX through AIN0
- VRY through AIN1
- Center calibration
- Percentage and direction reporting
- D1 indicates switch press
- D2 indicates movement away from center

The ADC input must not exceed 1.25 V. The 20 kΩ/10 kΩ divider converts a 3.3 V joystick output to approximately 1.1 V maximum.

> **Status:** Compiles, but hardware verification is paused until the planned resistors are available.

Primary source: [`05_adc_joystick/m4/src/main.c`](./05_adc_joystick/m4/src/main.c)

### 09 - BLE LED

This MSDK/Cordio application exposes D1 and D2 over BLE.

- Device name: **MAX-LED**
- Service UUID: `E0262760-08C2-11E1-9073-0E8AC72E1001`
- Data characteristic UUID: `E0262760-08C2-11E1-9073-0E8AC72E0001`
- Supports write, write-no-response, and notify
- Verified with nRF Connect
- Replies to the phone through notifications

Commands include:

```text
red on
green off
both toggle
status
help
R, r, G, g, B, b
```

Primary source: [`09_ble_led/main.c`](./09_ble_led/main.c)

<div align="center">

<img src=".github/assets/ble-command-loop.gif" alt="Animated BLE phone-to-board LED command flow" width="78%">

</div>

### 11 - TFT Dino Game

The Dino game uses the on-board 128 x 128 ST7735R panel and SW2 for jump/start input.

- RAM framebuffer
- Dirty-rectangle updates
- Direct GPIO OUT_SET/OUT_CLR panel writes
- 9-bit SPI words
- RGB565 byte-swapping
- Bitmap and text rendering
- Panel initialization by Zephyr
- Speed optimization enabled

The Zephyr `display_write()` path is too slow for this game and does not handle partial rectangles reliably in this configuration. The project therefore uses direct-register drawing after Zephyr initializes the panel.

Primary source: [`11_tft_dino_game/m4/src/main.c`](./11_tft_dino_game/m4/src/main.c)

<div align="center">

<img src=".github/assets/tft-dino-loop.gif" alt="Animated pixel-art preview of the TFT Dino game" width="78%">

</div>

### 12 - BLE Dino Game

This project ports the Dino game and BLE stack into MSDK.

- Advertised name: **MAX-DINO**
- Phone writes `J` to start/jump
- WSF handler executes the game
- 33 ms WSF timer drives gameplay
- Notifications report start and game-over states
- 4-frame jump input buffer

> **Status:** Builds successfully; board verification is still pending.

Primary source: [`12_ble_dino_game/dino_game.c`](./12_ble_dino_game/dino_game.c)

### 13 - One-Axis Zephyr Stepper

This project controls one TMC2209 on CNC Shield V3 X-slot from Zephyr.

Electrical wiring:

| Function | EvKit pin | CNC Shield |
|---|---|---|
| STEP | P0.8 / JH1 `8` | D2 |
| DIR | P0.9 / JH1 `9` | D5 |
| EN | Optional | D8 tied to GND |
| Shield 5 V / TMC2209 VCC_IO | 3.3 V from V_AUX | Shield `5V` |

The motor is configured for:

- 1.8-degree full steps
- 1/8 microstepping
- 1600 pulses per revolution
- 10 us STEP pulse
- Integer Q8 trapezoidal ramp
- Timer 1 alarm interrupt

Shell commands:

```text
motor enable
motor disable
motor move 1600
motor rev
motor speed 1600
motor stop
motor zero
motor status
motor test
```

The stepper code does not use printing or floating-point math inside the Timer 1 ISR.

Primary source: [`13_single_axis_stepper/m4/src/main.c`](./13_single_axis_stepper/m4/src/main.c)

### 14 - MSDK Stepper Motor Test

This MSDK example is the verified single-axis reference implementation.

- STEP: P0.8
- DIR: P0.9
- JH1 labels: `8` and `9`
- 400 pulses forward
- 400 pulses reverse
- 5 ms high / 5 ms low pulse timing
- Repeated forever
- EN is not driven in firmware

For the CNC shield, D8 must be tied to GND because this firmware leaves EN unmanaged.

> **Status:** Verified on hardware; the motor rotates.

Primary source: [`14_msdk_stepper_test/main.c`](./14_msdk_stepper_test/main.c)

### 15 - MSDK Dosa Spiral Prototype

This MSDK project is a motion-locked SCARA-style dosa spreader prototype. It contains inverse kinematics and a spiral path, but all motion is disabled until calibration flags are changed and the settings are validated.

It deliberately stops if:

- calibration is incomplete
- axes are not homed to a known zero
- a pump is not configured
- shoulder, elbow, or Z gear ratios are missing
- Z lead is missing
- the spiral dimensions are invalid
- the path is not reachable

Do not enable motion based only on nominal dimensions. First measure link offsets, gear ratios, joint limits, Z datum, nozzle/cup offsets, tawa center, homing switches, and emergency-stop behavior.

Primary source: [`15_msdk_dosa_spiral/main.c`](./15_msdk_dosa_spiral/main.c)

---

## Animated Demo Gallery

<div align="center">

| 🖥️ **Serial Shell** | 📡 **BLE Control** | 🦖 **TFT Game** |
|:---:|:---:|:---:|
| <img src=".github/assets/uart-shell-loop.gif" alt="UART shell LED animation" width="270"> | <img src=".github/assets/ble-command-loop.gif" alt="BLE command animation" width="270"> | <img src=".github/assets/tft-dino-loop.gif" alt="Pixel Dino game animation" width="270"> |
| [Open module 03](./03_uart_shell/) | [Open module 09](./09_ble_led/) | [Open module 11](./11_tft_dino_game/) |

</div>

The local GIFs loop without external image services. The banner, pin map, system map, and module journey are repository-hosted SVG graphics; their colors and layout remain crisp at different screen sizes.

<details>
<summary><strong>🎞️ More visual assets</strong></summary>

<div align="center">

![Animated learning workflow](.github/assets/learning-pulse.gif)

![Animated module progress](.github/assets/module-journey.svg)

</div>

</details>

---

## Board-Proof Media

> The animations below are explanatory previews. The UART screenshot and linked video are the repository's actual board evidence.

<div align="center">

<img src="uart_verification.png" alt="MAX32690 UART shell and blink verification screenshot" width="92%">

<br>

<em>Verified UART console, LED shell commands, board information, uptime, and button states.</em>

</div>

<details>
<summary><strong>▶️ Watch MSDK stepper motor proof</strong></summary>

<br>

[![Motor working sample](https://img.shields.io/badge/Watch-Motor_Working_Sample-8B5CF6?style=for-the-badge&logo=video&logoColor=white)](./14_msdk_stepper_test/video_working_sample.mp4)

The recorded MP4 demonstrates the verified MSDK motor test. It is linked directly rather than duplicated or re-encoded.

</details>

---

## Hardware Wiring Notes

### TMC2209 / CNC Shield V3

The proven and preferred wiring for the stepper experiments is:

```text
MAX32690 P0.8  -> JH1 "8" -> CNC Shield D2 -> TMC2209 STEP
MAX32690 P0.9  -> JH1 "9" -> CNC Shield D5 -> TMC2209 DIR
CNC Shield D8  -> GND                   -> TMC2209 ENN
V_AUX          -> CNC Shield 5 V
GND            -> CNC Shield GND
```

Set the CNC Shield JP11 V_AUX selector to **3V3**. The MAX32690 GPIO is not 5 V tolerant, and 3.3 V on the shield `5V` domain keeps TMC2209 VCC_IO in a compatible range.

Use 1/8 microstepping for the 1600-pulse-per-revolution assumptions:

- MS1 = GND
- MS2 = GND

Other microstep settings require the pulse-per-revolution constants to be updated.

<div align="center">

<img src=".github/assets/board-pinout.svg" alt="Colorful MAX32690 EVKIT pin map for LEDs, button, UART, TFT, and stepper" width="92%">

</div>

### Joystick

```text
Joystick VRX -> 20k resistor -> JH6 "0" -> 10k resistor -> GND
Joystick VRY -> 20k resistor -> JH6 "1" -> 10k resistor -> GND
Joystick SW  -> P2.0
Joystick VCC -> 3.3 V
Joystick GND -> GND
```

Remove JH6 jumpers connecting P3.0/P3.1 to the SWD/LPUART pins if those pins interfere with ADC operation.

### TFT

The on-board TFT is a 1.45-inch 128 x 128 ST7735R panel.

```text
P2.25 -> TFT CLK
P2.24 -> TFT MOSI
P2.11 -> TFT CS
```

The display is initialized by Zephyr and then updated through direct GPIO register access in the Dino/three-motor implementations.

---

## Development Environment

### Installed locations used in this repository

```text
C:\analog\cfs\2.3.0
C:\analog\cfs\2.3.0\SDK\zephyr\zephyr
C:\analog\cfs\2.3.0\SDK\MAX
C:\analog\cfs\2.3.0\Tools
```

The actual checkout also exists on the development machine at:

```text
C:\Users\tharu\cfs\2.3.0
```

Before cloning elsewhere, update absolute SDK and MSDK paths in project files and VS Code settings.

### Zephyr workspace layout

A normal Zephyr learning workspace follows this layout:

```text
NN_module_name/
├── NN_module_name.code-workspace
├── .cfs/
│   ├── max32690-tqfn.cfsconfig
│   ├── .cfsworkspace
│   └── .vscode/settings.json
└── m4/
    ├── CMakeLists.txt
    ├── prj.conf
    ├── src/main.c
    ├── boards/
    │   └── max32690evkit_max32690_m4.overlay
    └── <optional>.overlay
```

Open the workspace with its `.code-workspace` file. Use the CFS Config Tool to enable peripherals and pins in `.cfs/max32690-tqfn.cfsconfig`, then select **Generate**.

Generated files are not hand-edited:

- `m4/boards/max32690evkit_max32690_m4.overlay`
- generated board `.conf`

Put devicetree additions that must survive Config Tool regeneration in a separate overlay and add it before `find_package(Zephyr ...)`:

```cmake
set(EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_SOURCE_DIR}/stepper.overlay)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
```

### MSDK workspace layout

An MSDK workspace is a plain folder opened as a VS Code folder:

```text
project_name/
├── Makefile
├── project.mk
├── main.c
└── build/
```

Set these values in `project.mk`:

```make
MAXIM_PATH = C:/analog/cfs/2.3.0/SDK/MAX
PROJECT = project_name
BOARD = EvKit_V1
```

The output ELF is:

```text
build/project_name.elf
```

---

## Building

### Build a Zephyr workspace in CodeFusion Studio

1. Open the module's `.code-workspace` file.
2. Select `max32690evkit/max32690/m4`.
3. Build the CMake/Ninja target.
4. Flash the generated ELF or BIN.
5. Open the UART2 console at 115200, 8-N-1.

### Compile without modifying the workspace build directory

This command performs an out-of-tree compile check:

```bash
T=/c/analog/cfs/2.3.0/Tools
export PATH="$T/python:$T/python/Scripts:$T/cmake/bin:$T/dtc/bin:/c/analog/cfs/2.3.0:$T/git/bin:$PATH"
export ZEPHYR_BASE=C:/analog/cfs/2.3.0/SDK/zephyr/zephyr
export ZEPHYR_SDK_INSTALL_DIR=C:/analog/cfs/2.3.0/Tools/zephyr-sdk
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr

cd <workspace>/m4
cmake -G Ninja -B <scratch>/build -S . \
  -DBOARD=max32690evkit/max32690/m4 \
  -DPython3_EXECUTABLE=$T/python/python.exe
ninja -C <scratch>/build
```

### Build an MSDK project

Open a normal PowerShell and place the CFS tools, ARM GCC, and MSDK make in `PATH`:

```powershell
$env:PATH = "C:\analog\cfs\2.3.0\Tools\gcc\arm-none-eabi\bin;C:\analog\cfs\2.3.0;" + $env:PATH
cd C:\Users\tharu\cfs\2.3.0\14_msdk_stepper_test
make
```

Do not use Git Bash for MSDK builds. Git Bash's `uname` can switch MSDK into MSYS behavior and change expected build paths.

The make output should include:

```text
build/14_msdk_stepper_test.elf
```

For BLE projects:

```powershell
cd C:\Users\tharu\cfs\2.3.0\09_ble_led
make

cd C:\Users\tharu\cfs\2.3.0\12_ble_dino_game
make
```

### Cordio library build issue

Windows `cmd.exe` and old shell command-line limits can fail while archiving the Cordio object files.

The expected workaround was to let `make` compile the objects, then use an ARM archiver response file:

```powershell
cd C:\analog\cfs\2.3.0\SDK\MAX\Libraries\Cordio\bin\max32690_baremetal_T1_softfp
Get-ChildItem *.o -Name | Set-Content ..\objs.txt
& arm-none-eabi-ar -cr cordio_max32690_baremetal_T1_softfp.a @..\objs.txt
```

If a MSDK project is copied or `project.mk` changes, the Cordio static library may need a timestamp refresh because its dependency state follows the building project.

---

## Flashing and Debugging

The EV kit can be flashed and debugged with the on-board MAX32625PICO/debug interface.

1. Connect the USB/power cable.
2. Install the required SWD/debug adapters or headers.
3. Open the matching `.code-workspace` or project folder.
4. Select the Cortex-M4 build target.
5. Flash the ELF.
6. Reset the board.
7. Open COM12 or the UART2 port identified by the system.

For BLE projects, ensure JP7 RX_EN and JP8 TX_EN are installed on the EV kit if using UART trace output.

---

## Serial Console

Most Zephyr projects print status and proof messages to UART2.

Default settings:

```text
Baud: 115200
Data: 8 bits
Parity: None
Stop: 1
Flow control: None
COM port: COM12 (if available)
```

For MSDK serial commands, use an LF or CRLF where the application requires a line ending. Single-word commands in the stepper firmware may be accepted without a line ending, depending on the implementation.

---

## BLE Verification

To test [`09_ble_led`](./09_ble_led/):

1. Build and flash the MSDK BLE firmware.
2. Reset the board.
3. Open a BLE scanner such as nRF Connect.
4. Find device **MAX-LED**.
5. Connect to the peripheral.
6. Enable notifications on the Arm WP data characteristic.
7. Write commands such as `red on`, `green on`, `both off`, or `status`.

To test [`12_ble_dino_game`](./12_ble_dino_game/):

1. Build and flash the MSDK BLE Dino firmware.
2. Find device **MAX-DINO**.
3. Enable notifications on the data characteristic.
4. Write `J` to start or jump.

---

## Key Technical Lessons

### 1. Devicetree is the pin source

Use `GPIO_DT_SPEC_GET()` and node labels instead of scattering raw pin numbers through application code.

```c
static const struct gpio_dt_spec red =
    GPIO_DT_SPEC_GET(DT_NODELABEL(red_led), gpios);
```

### 2. Interrupt handlers stay short

The button and stepper designs do not print or perform large loops in ISRs. Interrupts wake a semaphore or arm the next timer alarm.

### 3. Complete clicks need pin-level state

Counting both press and release edges counted the button twice. The button module waits for release and reads the active-low pin level before changing state.

### 4. Zephyr counter alarms are one-shot

The timer alarm callback re-arms the alarm with a relative number of ticks. This is required for repeated PWM or step pulses.

### 5. The ADC reference limits the input

The MAX32690 ADC reference is 1.25 V. External joystick voltages need a divider and must not be sent directly to AIN pins.

### 6. Zephyr BLE support is not available as expected

Zephyr 4.3 in CFS 2.3.0 does not provide the required HCI support for the board radio. BLE projects in this repository use MSDK/Cordio.

### 7. The TFT is slow through generic `display_write()`

The generic pixel-write path is functionally and performance limited for this full-RAM game. The working implementation initializes the panel with Zephyr and performs direct 9-bit display writes for fast rectangles.

### 8. Generated overlays must be protected

Always keep extra devicetree files outside `m4/boards/` or in a separate named overlay that is explicitly added to `CMakeLists.txt`.

### 9. STEP/DIR wiring uses VDDIOH

Stepper and relay pins used for 3.3 V output are configured as VDDIOH pins. Do not assume every MAX32690 pin is 5 V tolerant.

### 10. Mechanical work needs calibration and limits

The 15-module concepts are not complete robotics controllers. A safe final implementation needs:

- homing switches
- encoder or another position verification method
- current-limiting and thermal monitoring
- independent emergency stop
- joint-limit switches
- collision envelope checks
- acceleration and jerk limits
- lost-step detection
- tool and batter safety controls

---

## Creating a New Module

Follow the repository convention:

1. Copy the most recent working workspace.
2. Rename it to `NN_module_name`.
3. Delete generated build directories and transient trace files.
4. Rename the `<old>.code-workspace` file.
5. Update `WorkspaceName` in `.cfs/.cfsworkspace`.
6. Update `cmake.sourceDirectory` in `.cfs/.vscode/settings.json`.
7. Set `project(...)` in `m4/CMakeLists.txt`.
8. Write the application in `m4/src/main.c`.
9. Keep earlier workspaces unchanged as mentor demonstration artifacts.

The module numbering does not need to be sequential while other peripherals are being learned, but it should remain descriptive and reproducible.

---

## SCARA and Dosa Motion Files

The repository contains extensive SCARA learning material:

- [`blink_led/.cfs/SCARA_Robot_Development_Guide_MAX32690_TMC2209.pdf`](./blink_led/.cfs/SCARA_Robot_Development_Guide_MAX32690_TMC2209.pdf)
- [`blink_led/.cfs/TMC2209_datasheet.PDF`](./blink_led/.cfs/TMC2209_datasheet.PDF)
- [`blink_led/.cfs/cnc-shield-v3_datasheet.pdf`](./blink_led/.cfs/cnc-shield-v3_datasheet.pdf)
- [`blink_led/.cfs/17HS_stepper_motor_datasheet.PDF`](./blink_led/.cfs/17HS_stepper_motor_datasheet.PDF)
- [`blink_led/.cfs/MAX32690_main_datasheet.pdf`](./blink_led/.cfs/max32690_main_datasheet.pdf)
- [`blink_led/.cfs/MAX32690_userguide.pdf`](./blink_led/.cfs/max32690_userguide.pdf)
- [`blink_led/.cfs/MAX32625PICO_datasheet.pdf`](./blink_led/.cfs/MAX32625PICO_datasheet.pdf)

The PDFs and source files are useful for:

- STEP/DIR/EN electrical behavior
- motor current and microstep configuration
- GPIO and voltage-domain selection
- MAX32690 memory, timer, and pin capabilities
- CNC Shield wiring
- SCARA inverse kinematics
- motor and output-shaft calibration

---

## Repository Maintenance

This checkout currently contains:

- build directories
- generated CMake and Kconfig files
- ELF, HEX, and BIN outputs
- Python `node_modules`
- PDF datasheets
- HTML trajectory visualizations
- MP4 and PNG proof media
- source backups and copied workspaces

Generated or temporary content should normally be excluded from Git by `.gitignore`, for example:

```gitignore
**/build/
**/.cfs/build/
**/tracefiles/
**/node_modules/
*.elf
*.bin
*.hex
*.map
*.stat
*.log
```

Keep these deliverables:

- source code
- CMake and project files
- Devicetree overlays
- Kconfig files
- `.code-workspace` files
- `.cfsconfig` configuration
- documentation
- selected verification photos/videos
- datasheet PDFs that are intentionally included

Do not commit credentials, private signing keys, or board-specific secrets.

---

## Status Legend

| Label | Meaning |
|---|---|
| **Verified** | Tested successfully on the EV kit |
| **Compiles** | Build succeeds; board/hardware proof is pending |
| **Built** | Firmware builds, with runtime verification pending |
| **Paused** | Waiting for hardware, parts, or external work |
| **Experimental** | Useful prototype requiring validation and calibration |
| **Planned** | Reserved for a future learning module |
| **Motion locked** | Safety/calibration flags prevent actuation |

---

## Contributing

This is primarily a personal learning repository, but fixes and improvements are welcome:

1. Preserve the numbered-workspace structure.
2. Leave previously working demos unchanged unless a bug is being fixed.
3. Put experimental code in a new workspace or clearly named folder.
4. Document pin assignments and devicetree changes.
5. Distinguish verified behavior from an untested build.
6. Never enable motion without homing, limits, and emergency-stop behavior.
7. Include a clear build status and test procedure.

---

## References

- [Analog Devices MSDK User Guide](https://analogdevicesinc.github.io/msdk/USERGUIDE/)
- [Analog Devices MSDK GitHub](https://github.com/analogdevicesinc/msdk)
- [Zephyr Project](https://docs.zephyrproject.org/)
- [nRF Connect for Mobile](https://www.nordicsemi.com/Products/Development-tools/nRF-Connect-for-mobile)

These links are useful for board setup, MSDK build system behavior, Zephyr APIs, and BLE phone testing.

<div align="center">

### <picture><source media="(prefers-color-scheme: dark)" srcset="https://readme-typing-svg.demolab.com?font=Fira+Code&weight=800&size=26&pause=1000&color=67E8F9&center=true&vCenter=true&width=650&lines=MAX32690+%E2%86%92+Zephyr+%E2%86%92+MSDK;LED+%E2%86%92+Shell+%E2%86%92+BLE+%E2%86%92+Motion;Build.+Flash.+Measure.+Improve."></source><img alt="Animated repository footer" src="https://readme-typing-svg.demolab.com?font=Fira+Code&weight=800&size=26&pause=1000&color=0891B2&center=true&vCenter=true&width=650&lines=MAX32690+%E2%86%92+Zephyr+%E2%86%92+MSDK;LED+%E2%86%92+Shell+%E2%86%92+BLE+%E2%86%92+Motion;Build.+Flash.+Measure.+Improve."></picture>

**Made for board demonstrations, mentor reviews, and incremental embedded-learning milestones.**

[![Back to Top](https://img.shields.io/badge/⬆-Back_to_Top-0EA5E9?style=for-the-badge)](#max32690-learning-and-scara-motion-projects)

</div>
