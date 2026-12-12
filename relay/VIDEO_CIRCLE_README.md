# v33 dosa spiral motion

`main.c` follows the values shown in `gemini-code-1794548708992 v33.html`:
L1 = 228 mm, L2 = 144 mm, center (161.22, 161.22) mm, outer radius 91 mm,
six outward turns, 2.5 spatial pitch factor, 0.30 rad/frame base speed and
1.6 deceleration exponent. At the edge it runs one complete 91 mm circle.
The positive-elbow inverse kinematics drives base X and elbow Z together.

The user-measured calibration is **27,480 STEP pulses per full X output-shaft
turn** and **31,000 per full Z output-shaft turn**. The HTML frame speed is
translated using a nominal 60 frames/s; STEP high is 10 us and low is at
least 100 us, following the working manual-control firmware. The resulting
physical duration can exceed the HTML animation time because GPIO, UART and
math operations take time. The trajectory is broken into 0.02-rad segments;
both motors' pulses are distributed across each segment's shared time slots.

To run, manually place the tool at the **spiral center (161.22, 161.22) mm**
using the positive-elbow pose shown by the HTML: approximately +8.18 degrees
base X and +108.41 degrees elbow Z. Send `SPIRAL` followed by Enter to UART2
at 115200 baud. `PING`, `STATUS`, `SPIRAL`, and `STOP` now work with the VS Code
Serial Monitor's **Line ending: None** setting. `MOVE` has arguments and still
requires **LF** or **CRLF**. Send `PING` first and check for `PONG`. Send
Ctrl+C to clear a partial command before retrying.
The firmware checks the whole path, waits three seconds, then
moves through the spiral and closing circle. Send `STOP` followed by Enter to
interrupt motion. After completion or STOP, manually return the tool to the
center before issuing `SPIRAL` again. `MOVE`, `PING` and `STATUS` remain
available. The vertical Y axis receives no STEP pulses during `SPIRAL`.

The controller has no homing sensor or encoder and therefore cannot confirm
the manually established starting pose or detect lost steps. Confirm joint
limits and tool clearance before running the full path.

Motor 1 base X: STEP P0.8 and DIR P0.9, GPIO Port 0 / JH1. Motor 3 elbow Z:
STEP P2.26 and DIR P2.27, GPIO Port 2 / JH5. Motor 2 vertical Y: STEP P2.28
and DIR P2.29, GPIO Port 2 / JH5. JH labels come from the existing wiring
notes; verify exact contacts against the EV kit schematic.

`main_before_v33_spiral.c` preserves the former UART controller. `project.mk`
compiles only `main.c`. The build output is `build/14_msdk_stepper_test.elf`.
