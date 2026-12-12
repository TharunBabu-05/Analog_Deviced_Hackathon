# MAX32690 dosa spiral prototype

This is a separate MSDK Makefile workspace based on the working three-motor
test. The control sequence is nozzle to center, dispense, retract, move the
rounded cup to the start of the path, lower it, trace a clockwise outward
spiral, then retract. It stops after one cycle.

The master prompt's measured shoulder and elbow lengths (228 mm, 144 mm) are
in `main.c`. The 1600 pulses per motor revolution setting is provisional. The
spiral path has a 5 mm starting radius, 50 mm ending radius and 10 mm pitch;
these are test defaults, not validated dosa dimensions.

## Before enabling motion

1. Confirm motor 1 is shoulder, motor 2 is elbow and motor 3 is a Z screw.
   Confirm DIR polarity, microstep setting, gear ratios and Z lead. The known
   electrical signals are motor 1 STEP P0.8 and DIR P0.9 (GPIO Port 0 / JH1),
   motor 2 STEP P2.28 and DIR P2.29 (GPIO Port 2 / JH5), motor 3 STEP P2.26
   and DIR P2.27 (GPIO Port 2 / JH5). The MCU datasheet confirms these are
   GPIOs; check the EV kit schematic for the header contact numbers.
2. Measure nozzle and cup XY offsets from the flange, tawa center in the
   shoulder frame, safe/dispense/contact Z values, Z travel and mechanical
   joint limits. Add joint-limit and collision-envelope checks to `solve_ik`.
   Verify the nozzle clears the tawa during spreading and the cup clears it
   while dispensing. Use a compliant cup contact; there is no force feedback.
3. Fit and wire a pump or valve through a suitable external driver. Choose an
   unused GPIO Port and JH pin from the EV kit schematic and define
   `PUMP_PORT` and `PUMP_PIN` in `main.c`. The code expects an active-high
   control signal. Calibrate `PUMP_TIME_MS` to a measured batter dose.
4. Fit and validate homing switches and an emergency stop in the final robot.
   This prototype has neither. Establish the three joint zero datums manually
   and set `AXES_HOMED_AND_AT_ZERO` only for a controlled bench trial. Current
   positions are open-loop commanded positions and reset when power cycles.
5. First test with motors disconnected from the hot mechanism and no batter.
   Then set `CALIBRATION_COMPLETE`, `PUMP_INSTALLED`, and `RUN_ONE_CYCLE` to 1
   after the preceding requirements are met. Defaults keep all motor outputs
   uninitialized and motion locked.

The path is generated in XY using a clockwise Archimedean spiral. Offset-tool
IK accounts for the cup and nozzle rotating with the second link. Joint steps
use a coordinated DDA at a conservative fixed pulse period. This first
prototype does not yet provide acceleration, encoder feedback, force control,
surface correction or verified collision avoidance. Program a real emergency
stop and homing routine before unattended use.

Build in a CodeFusion Studio MSDK terminal with `make`. This is an MSDK
project; it does not use `west`.
