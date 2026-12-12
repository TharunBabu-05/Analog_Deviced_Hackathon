# MAX32690 learning workspaces (CodeFusion Studio 2.3.0)

The user is learning the Analog Devices MAX32690 step by step and shows each
module to their mentors as proof. **Every module gets its own CFS workspace**
in this folder, named `NN_module_name` (e.g. `02_button_input`, `03_uart_shell`).

## Board / toolchain
- SoC: MAX32690 (TQFN), board EvKit_V1, Zephyr 4.3.0, target `max32690evkit/max32690/m4`
- Cortex-M4F @ 120 MHz (IPO). RISC-V core unused.
- Flash: code partition 3008 KB @ 0x10000000, coredump partition 64 KB @ 0x102F0000. SRAM 768 KB.
- D1 = red LED, P0.14, active-low, DT label `red_led` (alias `led0`)
- D2 = green LED, P2.12, active-low, DT label `green_led`
- Push button: P4.0, active-low with pull-up, DT label `pb0`, `INPUT_KEY_0`
- Console: UART2 (P1.9 RX / P1.10 TX), 115200 8N1, shows up as COM12 on the PC
- All other peripherals (ADC, timers, I2C, SPI, CAN, WDT, RTC, TRNG, USB, DMA, 1-Wire)
  are disabled in the generated overlay.

## Workspace layout
- `<ws>/<ws>.code-workspace`: open this in VS Code
- `<ws>/.cfs/max32690-tqfn.cfsconfig`: hardware config (Config Tool). It **generates**
  `m4/boards/max32690evkit_max32690_m4.overlay` and `.conf`, so don't hand-edit those.
  Enable peripherals and pins in the Config Tool, then Generate.
- `<ws>/m4/src/main.c`: application code
- `<ws>/m4/prj.conf`: Kconfig (e.g. `CONFIG_PWM=y`, `CONFIG_ADC=y`, `CONFIG_SHELL=y`)
- `<ws>/m4/CMakeLists.txt`: add extra `.c` files to `target_sources`

## Creating a new module workspace
Copy the previous working workspace, then:
1. `cp -r <prev> NN_name`, then delete `NN_name/m4/build`, `NN_name/.cfs/build`, `NN_name/m4/tracefiles/*`
2. Rename `<prev>.code-workspace` to `NN_name.code-workspace`
3. Replace the old name with the new one in `.cfs/.cfsworkspace` (`WorkspaceName`) and
   `.cfs/.vscode/settings.json` (`cmake.sourceDirectory`, an absolute path)
4. Set `project(...)` in `m4/CMakeLists.txt`
5. Write the new `m4/src/main.c`. Leave earlier workspaces untouched (they are demos).

## Code style
Zephyr APIs with `gpio_dt_spec` from DT node labels, `printf` status messages to the
console (the console log is the proof for mentors), no `printf` inside ISRs, debounce
buttons (50 ms) and hand work to the main thread with a semaphore.

## Module progress
| # | Workspace | Status |
|---|---|---|
| 01 | `blink_led` | Done, verified on board: D1 and D2 blink alternately every 500 ms |
| 02 | `02_button_input` | Done. Interrupt wakes main, which waits for release then steps red, green, both, off. (Edge-only debounce double-counted press+release; reading the pin level fixed it.) |
| 03 | `03_uart_shell` | Done. `CONFIG_SHELL=y`; commands `led on/off/toggle/blink/stop/status`, `button`, `board` |
| 04 | `04_pwm_fade` | Done, verified on board. Timer-interrupt (software) PWM: Timer 1 counter alarm re-armed every 100 us, 50 levels at 200 Hz, cross-fades D1/D2 |
| 11 | `11_tft_dino_game` | Done, verified on board (upright, smooth). Chrome dino game on the on-board TFT, SW2 jumps. RAM framebuffer + dirty-rect flushes; direct-register bit-banged pixels; speed-optimised build |
| 12 | `12_ble_dino_game` (**MSDK**) | Builds, not yet verified on board. Module 11 ported to MSDK (`dino_game.c`) + module 09 BLE. Advertises "MAX-DINO"; phone writes "J" to jump/start (4-frame jump buffer), notifications on start/game over. Game runs as a WSF handler on a 33 ms WsfTimer. Panel init re-implemented with the Zephyr DTS values (no Zephyr driver in MSDK) |
| 05 | `05_adc_joystick` | **Paused: user is getting resistors.** Compiles, not yet verified on board. Dual-axis joystick: VRX/VRY via 20k/10k dividers into AIN0/AIN1 (JH6 "0"/"1"), SW on P2.0 (VDDIOH, pull-up). Prints raw/mV/%/direction; D1 = SW, D2 = stick moved |
| 06 | I2C / SPI sensor | Planned (user will do later) |
| 07 | Watchdog / RTC / low power | Planned (user will do later) |
| 08 | Zephyr threads and IPC | Planned (user will do later) |
| 09 | `09_ble_led` (**MSDK, not Zephyr**) | Done, verified on board with nRF Connect. Phone controls D1/D2 over BLE: advertises "MAX-LED", text commands written to the Arm WP data characteristic. Next step: dino game controlled from the phone (needs porting the game to MSDK) |
| 10 | RISC-V second core (new multi-core workspace) | Planned |
| 13 | `13_single_axis_stepper` | Compiles, not yet verified on board. SCARA guide sections 6+7 (guide "Phase 2/3"; user calls them "Phase 6/7"). One TMC2209 on CNC Shield V3 X slot: STEP P0.8 (JH1 "8")->D2, DIR P0.9 (JH1 "9")->D5, shield EN tied to GND (en-gpios optional, removed), V_AUX->shield 5V. (Was P2.26-28 on JH5; switched to the pins proven by 14_msdk_stepper_test.) STEP pulse 10 us. Shield "5V" pin fed 3.3 V from V_AUX (JP11 = 3V3) because MAX32690 GPIO is not 5 V tolerant and TMC2209 VIH = 0.7*VCC_IO. Timer 1 alarm ISR per step, Q8 integer trapezoid ramp. Shell `motor enable/disable/move/rev/speed/stop/zero/status/test`; SW2 = 1 rev fwd/back test. 1/8 microstep (MS1=MS2=0) = 1600 steps/rev |

| 14 | `14_msdk_stepper_test` (**MSDK**, from Hello_World) | **Verified on board: motor rotates.** User-provided test: STEP P0.8 / DIR P0.9 (JH1 "8"/"9", VDDIOH), 400 pulses at 5 ms/5 ms, fwd then rev, forever. Does NOT drive EN, so shield D8 must be tied to GND |

SCARA project docs (PDFs) are in `blink_led/.cfs/`: SCARA_Robot_Development_Guide, TMC2209, CNC shield V3, 17HS motor, MAX32690 datasheet/user guide, MAX32625PICO (debugger).

Update this table when a module is finished.

## Hardware notes learned so far
- **Hardware timer PWM can't drive the on-board LEDs.** P0.14 (D1) only has TMR0B_IOB
  (AF2): the MSDK connects that pin only in 16-bit B mode, and `tmr_revb.c` says
  "TIMER_16B only supports compare, oneshot and continuous modes" (no PWM). Tried
  Zephyr `pwm_max32` (32-bit, A output) + toggling CTRL1.OUTBEN_A both ways on the
  board: D1 stayed fully on. P2.12 (D2) only has PT15 (pulse train). For real hardware
  PWM, use a TMRn IOA pin on a header with an external LED.
- **ADC:** 12-bit SAR, internal ref 1.25 V, so the input range is 0..1.25 V. The MAX32690 has
  **no input scaling** (driver accepts only `ADC_GAIN_1`) and only REF_INTERNAL or EXT0.
  External signals above 1.25 V need a resistor divider. EvKit analog header JH6 pins
  "0"/"1"/"2" = AIN0/1/2 = P3.0/P3.1/P3.2 (JH6 jumpers can tie P3.0/P3.1 to the SWD
  connector's LPUART, so remove them). Channels go in the overlay's `zephyr,user io-channels`.
- **On-board TFT:** 1.45" 128x128, ST7735R, `zephyr,display` = `&st7735`, over **bit-banged**
  3-wire SPI (P2.25 CLK, P2.24 MOSI, P2.11 CS, all VDDIOH). Controller RAM 130x132
  (visible offset guessed 1,2). RGB565 must be byte-swapped (BSWAP_16). Needs
  CONFIG_DISPLAY, MIPI_DBI, SPI, and `CONFIG_SPEED_OPTIMIZATIONS=y` instead of `NO_OPTIMIZATIONS`.
  - **Don't use `display_write()` for game graphics.** (1) Bug: with pitch > width, each row
    sends pitch*2 bytes, so partial rects come out as diagonal smears. (2) It does one SPI
    transaction per byte: a full clear took 952 ms and the game ran at 3-4 fps.
    Fix used in `11_tft_dino_game`: let Zephyr init the panel, call `display_blanking_off`,
    then bit-bang CASET/RASET/RAMWR yourself via GPIO2 OUT_SET/OUT_CLR (offsets 0x1C/0x20).
    Protocol: 9-bit words, MSB first, mode 0, bit 8 = D/C (1 = data), CS active-low.
  - With the board's `madctl = 0xc0`, the native picture is rotated 90 degrees relative to
    the board's silkscreen. The game rotates in software (`SCREEN_ROTATION 1`, unconfirmed).
- **Bluetooth: Zephyr 4.3 in CFS 2.3.0 has no HCI driver for the MAX32690 radio**, so BLE
  projects use the MSDK + Cordio stack (`SDK/MAX/Examples/MAX32690/Bluetooth`). An MSDK
  project is a plain folder (open with File > Open Folder), built by `make` with
  `project.mk` (set `MAXIM_PATH`, `BOARD = EvKit_V1`, `PROJECT = <folder name>` so CFS
  finds `build/<folder>.elf`). `09_ble_led` is based on `BLE_periph`:
  - Service `E0262760-08C2-11E1-9073-0E8AC72E1001`, data characteristic `...0E8AC72E0001`
    (write / write-no-rsp / notify). Phone writes go to `appRxCallback` in main.c;
    `PeriphTXData()` notifies back. Advertised name is set in `periph_main.c`.
  - The Cordio platform uses LEDs as "CPU active"/"error"; call `PalLedDeInit()` at the top
    of main() to free them. Use `LED_On/LED_Off(0=red, 1=green)`. `board.h` already defines
    `LED_RED`/`LED_GREEN`, so use other names.
  - **Build gotcha:** archiving the Cordio library (410 objects) exceeds Windows' command-line
    limit (cmd: 8 KB; MSYS cygpath: 32 KB). Workaround: let make compile it, then in
    `SDK/MAX/Libraries/Cordio/bin/max32690_baremetal_T1_softfp/` run
    `ls *.o > ../objs.txt && arm-none-eabi-ar -cr cordio_max32690_baremetal_T1_softfp.a @../objs.txt`.
    The .a depends on the *building project's* project.mk, so after editing or copying a
    project.mk (new project!), touch the .a (`(Get-Item <.a>).LastWriteTime = Get-Date`).
    Build from PowerShell with PATH = Tools\gcc\arm-none-eabi\bin; C:\analog\cfs\2.3.0 (make.exe);
    System32. **Not** Git Bash: `uname` there switches the MSDK to MSYS mode.
- Pins known free on the EvKit board DTS: P2.0 (used for joystick SW).
- Zephyr `counter_max32_timer` can't set a custom top value (only max). Alarms are
  one-shot, so for a periodic tick, re-arm the relative alarm inside its callback.
- Extra devicetree that must survive Config Tool regeneration goes in a separate
  `m4/<name>.overlay`, added in CMakeLists.txt *before* `find_package` with
  `set(EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_SOURCE_DIR}/<name>.overlay)`.
- SDK paths: Zephyr `C:/analog/cfs/2.3.0/SDK/zephyr/zephyr`, MSDK `C:/analog/cfs/2.3.0/SDK/MAX`.

## Compile-checking from a chat (without touching the workspace's build dir)
```bash
T=/c/analog/cfs/2.3.0/Tools
export PATH="$T/python:$T/python/Scripts:$T/cmake/bin:$T/dtc/bin:/c/analog/cfs/2.3.0:$T/git/bin:$PATH"
export ZEPHYR_BASE=C:/analog/cfs/2.3.0/SDK/zephyr/zephyr ZEPHYR_SDK_INSTALL_DIR=C:/analog/cfs/2.3.0/Tools/zephyr-sdk ZEPHYR_TOOLCHAIN_VARIANT=zephyr
cd <ws>/m4 && cmake -G Ninja -B <scratch>/build -S . -DBOARD=max32690evkit/max32690/m4 -DPython3_EXECUTABLE=$T/python/python.exe && ninja -C <scratch>/build
```
