"""Sample WPILib (RobotPy) program for the Romi, run in simulation mode.

It talks the HALSim WebSocket protocol to the romi_wpilib_bridge node:

    robotpy sim --nogui --ws-client    (HALSIMWS_HOST / HALSIMWS_PORT select the bridge)

Channel layout follows the Romi convention (see
docs/design/spec-addenda/wpilib-mapping.md): PWM 0 left motor, PWM 1 right
motor, DIO 4/5 left encoder, DIO 6/7 right encoder, DIO 0/1/2 buttons A/B/C,
DIO 1/2/3 green/red/yellow LEDs, built-in gyro and accelerometer.

In teleop it drives forward at TELEOP_SPEED (an env var, default 0.5 of full
output) and prints a line per second so a test can see the sensor values that
came back through the bridge. A driver-station joystick axis 1 (forward) and 0
(turn), if present, overrides the fixed output.
"""
import os

import wpilib
import wpilib.drive

import romi


class MyRobot(wpilib.TimedRobot):
    def robotInit(self):
        self.left = wpilib.Spark(0)
        self.right = wpilib.Spark(1)
        self.right.setInverted(True)
        self.left_enc = wpilib.Encoder(4, 5)
        self.right_enc = wpilib.Encoder(6, 7)
        self.gyro = romi.RomiGyro()
        self.accel = wpilib.BuiltInAccelerometer()
        self.button_a = wpilib.DigitalInput(0)
        self.green = wpilib.DigitalOutput(1)
        self.red = wpilib.DigitalOutput(2)
        self.yellow = wpilib.DigitalOutput(3)
        self.stick = wpilib.Joystick(0)
        self.speed = float(os.environ.get("TELEOP_SPEED", "0.5"))
        self._tick = 0
        # Motor safety is off: the bridge, not this program, owns the watchdog.
        self.left.setSafetyEnabled(False)
        self.right.setSafetyEnabled(False)

    def teleopInit(self):
        self.yellow.set(True)

    def teleopPeriodic(self):
        fwd, turn = self.speed, 0.0
        axes = self._axes()
        if axes[0] or axes[1]:
            fwd, turn = -axes[1], axes[0]
        self.left.set(fwd + turn)
        self.right.set(fwd - turn)
        self._report()

    def _axes(self):
        # getRawAxis raises on a missing axis; no joystick means (0, 0).
        n = self.stick.getAxisCount()
        return (
            self.stick.getRawAxis(0) if n > 0 else 0.0,
            self.stick.getRawAxis(1) if n > 1 else 0.0,
        )

    def disabledInit(self):
        self.yellow.set(False)

    def _report(self):
        self._tick += 1
        if self._tick % 50 == 0:  # TimedRobot period is 20 ms -> once a second
            print(
                "STATE enc=%d,%d gyroZ=%.2f accelX=%.3f buttonA=%d axes=%.2f,%.2f"
                " ENABLED=%d"
                % (
                    self.left_enc.get(),
                    self.right_enc.get(),
                    self.gyro.getAngleZ(),
                    self.accel.getX(),
                    int(self.button_a.get()),
                    *self._axes(),
                    int(self.isEnabled()),
                ),
                flush=True,
            )

    def robotPeriodic(self):
        if not self.isTeleopEnabled():
            self._report()

