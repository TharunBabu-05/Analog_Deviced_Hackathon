# X and Z circle setup

The main motion mode is `RUN_XZ_CIRCLE=1`. The user confirmed motor 1 is the
base X rotation, motor 2 is vertical Y, and motor 3 is elbow Z. The circle
routine configures and drives motor 1 and motor 3 only. Motor 2 pins are left
untouched.

The circle is a horizontal endpoint path. Measured links are L1 = 228 mm and
L2 = 144 mm. `CIRCLE_CENTER_X_MM`, `CIRCLE_CENTER_Y_MM`, and
`CIRCLE_RADIUS_MM` describe the desired circle relative to the base shoulder
pivot. The temporary settings are center (240, 0) mm and radius 20 mm. These
are planning values only and must be checked against the actual tawa position.
`X_PULSES_PER_JOINT_REV` and `Z_PULSES_PER_JOINT_REV` use trial values of
8000 and 12000. Measure the pulses for one full physical output-joint
revolution, including any gearing, before relying on the drawn circle.

Before starting, manually place the cup at the first trial circle point:
(260, 0) mm relative to the base shoulder pivot, with the elbow-up joint
configuration. The program waits for a press and release of the EV kit's
onboard PB0 button (GPIO Port 4, board switch, no JH connection needed).
At that moment it uses the current pose as the first circle point; it does
not perform an automatic homing move. The program checks IK reachability,
then continuously follows a
clockwise circle. It does not use the batter pump or vertical axis.

Pin references inherited from the working motor test: X base motor STEP P0.8,
DIR P0.9 on GPIO Port 0 / JH1; vertical Y motor STEP P2.28, DIR P2.29 on
GPIO Port 2 / JH5; Z elbow motor STEP P2.26, DIR P2.27 on GPIO Port 2 / JH5.
Verify the physical JH contacts against the EV kit schematic.

There is no encoder, homing switch, collision detection, or measured tool
offset in this project. Its path is a commanded trajectory, not verified
physical tracing. Keep the first test clear of the tawa and end stops.

The build output is `build/CM4.elf`, matching CodeFusion Studio's program
setting and the J-Link project. Rebuild and flash that image after editing.
