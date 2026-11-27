// romi_ros_fw — Romi 32U4 Control Board firmware for the ROS fleet.
//
// Replaces the WPILib Romi firmware. The Raspberry Pi on the Romi talks to
// this sketch over I2C (bus 1, address 20) through Pololu's PololuRPiSlave
// shared buffer, and the romi_base ROS node on the Pi drives it.
//
// The buffer is Pololu's RomiRPiSlaveDemo layout, byte for byte, so Pololu's
// own pi/a_star.py still works against it, with three bytes appended:
//
//   off  field              type       written by
//    0   yellow,green,red   bool x3    Pi   (LEDs)
//    3   buttonA,B,C        bool x3    Romi
//    6   leftMotor          int16      Pi   (-300..300)
//    8   rightMotor         int16      Pi
//   10   batteryMillivolts  uint16     Romi
//   12   analog[6]          uint16 x6  Romi
//   24   playNotes          bool       Pi sets, Romi clears
//   25   notes[14]          char       Pi   (PololuBuzzer notation)
//   39   leftEncoder        int16      Romi (wraps; the Pi unwraps deltas)
//   41   rightEncoder       int16      Romi
//   43   heartbeat          uint8      Pi   (incremented on every command)
//   44   magic              uint8      Romi (always 'R': this firmware is loaded)
//   45   version            uint8      Romi (FW_VERSION)
//
// Safety: if the heartbeat byte stops changing for WATCHDOG_MS the motors are
// stopped, so a crashed node, a dropped Wi-Fi link or an unplugged Pi cannot
// leave the robot driving.
//
// Build: ./build.sh (arduino-cli, FQBN pololu-a-star:avr:a-star32U4).

#include <Romi32U4.h>
#include <PololuRPiSlave.h>

static const uint8_t FW_MAGIC = 'R';
static const uint8_t FW_VERSION = 1;
static const uint16_t WATCHDOG_MS = 500;
static const int16_t MAX_SPEED = 300;

struct Data
{
  bool yellow, green, red;
  bool buttonA, buttonB, buttonC;

  int16_t leftMotor, rightMotor;
  uint16_t batteryMillivolts;
  uint16_t analog[6];

  bool playNotes;
  char notes[14];

  int16_t leftEncoder, rightEncoder;

  uint8_t heartbeat;
  uint8_t magic;
  uint8_t version;
};

// The 5 us delay is the one Pololu's RomiRPiSlaveDemo uses: it works around
// the Raspberry Pi's I2C clock-stretching bug.
PololuRPiSlave<struct Data, 5> slave;
PololuBuzzer buzzer;
Romi32U4Motors motors;
Romi32U4ButtonA buttonA;
Romi32U4ButtonB buttonB;
Romi32U4ButtonC buttonC;
Romi32U4Encoders encoders;

static uint8_t lastHeartbeat = 0;
static uint32_t lastHeartbeatMs = 0;

static int16_t clampSpeed(int16_t s)
{
  if (s > MAX_SPEED) return MAX_SPEED;
  if (s < -MAX_SPEED) return -MAX_SPEED;
  return s;
}

void setup()
{
  slave.init(20);

  // Start with a stopped robot and a buffer that identifies this firmware.
  slave.updateBuffer();
  slave.buffer.leftMotor = 0;
  slave.buffer.rightMotor = 0;
  slave.buffer.playNotes = false;
  slave.buffer.magic = FW_MAGIC;
  slave.buffer.version = FW_VERSION;
  slave.finalizeWrites();

  buzzer.play("v10>>g16>>>c16");
  lastHeartbeatMs = millis();
}

void loop()
{
  slave.updateBuffer();

  slave.buffer.buttonA = buttonA.isPressed();
  slave.buffer.buttonB = buttonB.isPressed();
  slave.buffer.buttonC = buttonC.isPressed();
  slave.buffer.batteryMillivolts = readBatteryMillivolts();
  for (uint8_t i = 0; i < 6; i++)
  {
    slave.buffer.analog[i] = analogRead(i);
  }

  ledYellow(slave.buffer.yellow);
  ledGreen(slave.buffer.green);
  ledRed(slave.buffer.red);

  uint32_t now = millis();
  if (slave.buffer.heartbeat != lastHeartbeat)
  {
    lastHeartbeat = slave.buffer.heartbeat;
    lastHeartbeatMs = now;
  }
  bool alive = (now - lastHeartbeatMs) < WATCHDOG_MS;
  if (alive)
  {
    motors.setSpeeds(clampSpeed(slave.buffer.leftMotor),
                     clampSpeed(slave.buffer.rightMotor));
  }
  else
  {
    motors.setSpeeds(0, 0);
  }

  // Start the tune and return: waiting for it here would freeze the motors
  // and the encoder reports for the length of the tune.
  if (slave.buffer.playNotes)
  {
    buzzer.play(slave.buffer.notes);
    slave.buffer.playNotes = false;
  }

  slave.buffer.leftEncoder = encoders.getCountsLeft();
  slave.buffer.rightEncoder = encoders.getCountsRight();
  slave.buffer.magic = FW_MAGIC;
  slave.buffer.version = FW_VERSION;

  slave.finalizeWrites();
}
