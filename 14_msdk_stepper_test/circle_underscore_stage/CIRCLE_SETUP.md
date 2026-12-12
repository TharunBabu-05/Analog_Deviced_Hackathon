# SCARA circle simulator and selected-circle firmware trial

Open `scara_robot_top_view.html`. Enter a circle's center X, center Y, and
radius in millimetres, then click **Add circle**. Select any saved circle to
highlight it, and click **Trace selected circle** for one clockwise lap.
Each traced circle keeps its own coloured line. Drag the green target or move
either joint slider to leave a green line. Use the circle list to remove a
circle, or **Clear lines** to remove traces while keeping the saved circles.
The form accepts circles whose full path stays within the arm's ideal reach
of 84–372 mm from the base pivot. The canvas grows with the browser window.

The simulator and `main.c` use 228 mm and 144 mm links. The default circle
matches the selected C13 circle in the screenshot: center (215, -20) mm and
radius 130 mm relative to the base pivot. Circles added in the HTML are
previews; `main.c` commands this default circle. Its start point is
(345, -20) mm. Before running the firmware, manually place the tip at that
point in the elbow-up pose (base approximately -20.35 degrees, elbow +44.66
degrees). Firmware waits three seconds after start, then commands one circle
and stops. Both rotary joints move in coordinated time slots. Vertical Y
stays still.

Motor 1 base X uses STEP P0.8 and DIR P0.9, GPIO Port 0 / JH1. Motor 3
elbow Z uses STEP P2.26 and DIR P2.27, GPIO Port 2 / JH5. Motor 2 vertical
Y uses STEP P2.28 and DIR P2.29, GPIO Port 2 / JH5, but is untouched by this
program. The JH assignments are from earlier wiring notes; confirm actual
contacts against the EV kit schematic.

`X_PULSES_PER_OUTPUT_REV=8000` and `Z_PULSES_PER_OUTPUT_REV=12000` are trial
values. The 130 mm radius path commands about 3304 X pulses and 8660 Z pulses
in total. Each STEP is high for 1500 us and low for 1500 us, so programmed
delays total about 28 seconds for a lap. There is no universal maximum count;
measure one full output-joint turn for each axis to make the physical radius
accurate. The circle approaches within about 86 mm of the base pivot, close
to the ideal 84 mm inner reach. The GPIO STEP/DIR code cannot detect the actual tip position,
collisions, or travel stops. Test with the arm clear of the pan and fixtures.

The MSDK build generates `build/14_msdk_stepper_test_.elf`, matching the CFS
program-file setting for this underscore folder. `motor_tft_main.c` is a
separate Zephyr source and is excluded from this MSDK build.
