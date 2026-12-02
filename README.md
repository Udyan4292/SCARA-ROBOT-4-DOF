SCARA ROBOT - THREE-AXIS VERSION

This project controls only the three stepper-driven axes:
- J1: base rotation
- J2: second-arm rotation
- Z: vertical linear movement

Yaw and gripper servo movement have been removed from both the Arduino
firmware and the Python GUI. Servo libraries, initialization, UI controls,
and GRIP/YAW serial command handlers are removed.

Project files:
1. main.py
2. arduino_communication.py
3. position_manager.py
4. robot_kinematics.py
5. Arduino/SCARA_Firmware_3_Axis/SCARA_Firmware_3_Axis.ino

The original J1/J2/Z pin assignments, limit switches, homing logic, pulse
conversions, GUI limits, and Cartesian kinematics are retained.

Before operating:
- Upload the new .ino firmware to the Arduino Uno.
- Close Arduino Serial Monitor before connecting from the Python GUI.
- Confirm motor power, wiring, and limit-switch operation.
- Test homing and small movements first with the workspace clear and the
  physical motor power cutoff accessible.

This is a code-level removal only. It does not physically disconnect the
MG996R yaw servo or MG90S gripper servo. Disconnect their signal and power
wiring if they should remain electrically inactive.
