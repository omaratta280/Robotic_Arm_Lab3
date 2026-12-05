# Hardware notes — four servos, one per joint

`wiring_diagram.svg` shows the Arduino Uno, the four servos and the external supply (open it in a browser).

| Arduino pin | Servo | Joint | Joint 0° = servo | Joint range → servo range |
|---|---|---|---|---|
| D9 | Servo 1 signal | joint1 (base yaw) | 90° | −80…+80° → 10…170° |
| D10 | Servo 2 signal | joint2 (shoulder) | 90° | −80…+80° → 10…170° |
| D11 | Servo 3 signal | joint3 (elbow) | 30° | −20…+140° → 10…170° |
| D12 | Servo 4 signal | joint4 (wrist) | 30° | −20…+140° → 10…170° |
| GND | supply − and all servo GND wires | | | common ground |
| USB | PC | | | Arduino power + serial, 115200 baud |

**Power:** an external regulated 5–6 V supply rated **at least 4 A**, e.g. a 5 V 4–5 A adapter or a UBEC. Four servos can draw over 1 A each when they start or stall. Put a 1000 µF capacitor across the servo supply rail. Never power the servos from the Arduino 5V pin.

**Horn mounting (important for joints 3 and 4):** the arm can bend joints 3 and 4 much further down (up to +140°) than up (−20°). On these two servos, joint angle 0° (the link straight in line with the previous one) is therefore **servo 30°**, not 90°:
1. Upload the firmware (it moves every servo to its HOME angle: 90, 90, 30, 30).
2. With power on and the servos holding HOME, fit each horn so that its link is in the zero pose: L1 vertical; L2, L3 and the gripper horizontal and in line.
3. Check the direction: increasing the servo angle must tip joints 2–4 **down** and turn joint1 **counter-clockwise seen from above**. If a servo turns the other way, set its `servo_sign` to −1 in `bridge.yaml`, or mount the servo the other way round.

Calibration values go into `src/arm_hardware/config/bridge.yaml` **and** the `HOME_DEG / MIN_DEG / MAX_DEG` arrays of `firmware/arm_servo_firmware/arm_servo_firmware.ino` (HOME = center + offset). `python3 -m pytest tools/test_model_consistency.py` checks that the two files agree.
