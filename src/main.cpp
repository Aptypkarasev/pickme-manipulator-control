#include <Arduino.h>
#include "SPI.h"
#include "TMC2209.h"


#define BAUDRATE 500000
#define REPLY_DELAY 100
#define ESP_PORT Serial1
#define NUM_MOTORS 6
#define DEGREE_PER_STEP 0.046875

// Stepper0
#define DIR0 53
#define STEP0 52
// Stepper1
#define DIR1 51
#define STEP1 50
// Stepper2
#define DIR2 49
#define STEP2 48
// Stepper3
#define DIR3 47
#define STEP3 46
// Stepper4
#define DIR4 45
#define STEP4 44
// Stepper5
#define DIR5 43
#define STEP5 42
// Stepper6
#define DIR6 41
#define STEP6 40

String uartBuffer = "";

TMC2209::SerialAddress addresses[NUM_MOTORS] = {
    TMC2209::SERIAL_ADDRESS_0,
    TMC2209::SERIAL_ADDRESS_2,
    TMC2209::SERIAL_ADDRESS_1,
    TMC2209::SERIAL_ADDRESS_3,
    TMC2209::SERIAL_ADDRESS_0,
    TMC2209::SERIAL_ADDRESS_1};


class Motor
{
public:
  HardwareSerial *serial;
  TMC2209 driver;

  float stepsPerDegree;
  float speed = 0;
  bool isRunning = false;
  bool isCW = false;
  float currentAngle = 0.0;
  uint8_t id;
  uint8_t step_pin;
  uint8_t dir_pin;
  uint8_t freq = 90;
  uint8_t motor_current = 60;
  uint8_t stall = 200;
  uint8_t hold_current = 10;
  uint8_t micro_step = 0;

  Motor(HardwareSerial *port, uint8_t motor_id, uint8_t motor_step_pin, uint8_t motor_dir_pin, float degreePerStep)
  {
    stepsPerDegree = 1 / degreePerStep;
    serial = port;
    id = motor_id;
    step_pin = motor_step_pin;
    dir_pin = motor_dir_pin;
    pinMode(step_pin, OUTPUT);
    pinMode(dir_pin, OUTPUT);
  }

  void setup_driver(TMC2209::SerialAddress addr)
  {
    bool state = false;
    driver.setup(*serial, BAUDRATE, addr);
    driver.setReplyDelay(REPLY_DELAY);
    while (!state)
    {
      if (driver.isSetupAndCommunicating())
      {
        Serial.println("Stepper driver" + (String)id + "is setup and communicating!");
        Serial.println("Try turning driver power off to see what happens.");
        state = true;
      }
      else if (driver.isCommunicatingButNotSetup())
      {
        Serial.println("Stepper driver" + (String)id + "is communicating but not setup!");
        Serial.println("Running setup again...");
        driver.setup(*serial, BAUDRATE, addr);
        driver.setReplyDelay(REPLY_DELAY);
      }
      else
      {
        Serial.println("Stepper driver" + (String)id + "is not communicating!");
        Serial.println("Try turning driver power on to see what happens.");
      }
      delay(500);
    }
  }

  void set_initial_config()
  {
    driver.setRunCurrent(motor_current);
    driver.setStallGuardThreshold(stall);
    driver.setMicrostepsPerStepPowerOfTwo(micro_step);
    driver.setHoldCurrent(hold_current);
    driver.setStandstillMode(driver.FREEWHEELING);
    driver.enableAutomaticCurrentScaling();
    driver.enableAutomaticGradientAdaptation();
    driver.enable();
  }

  void move_steps(int num_steps, bool dir)
  {
    // driver.moveUsingStepDirInterface();
    digitalWrite(dir_pin, dir);
    for (int i = 0; i < num_steps; i++)
    {
      digitalWrite(step_pin, HIGH);
      delayMicroseconds(freq);
      digitalWrite(step_pin, LOW);
      delayMicroseconds(freq);
    }
  }
};

Motor motors[NUM_MOTORS] = {
    Motor(&Serial2, 0, STEP0, DIR0, DEGREE_PER_STEP),
    Motor(&Serial2, 1, STEP1, DIR1, DEGREE_PER_STEP),
    Motor(&Serial2, 2, STEP2, DIR2, DEGREE_PER_STEP),
    Motor(&Serial2, 3, STEP3, DIR3, DEGREE_PER_STEP),
    Motor(&Serial3, 4, STEP4, DIR4, DEGREE_PER_STEP),
    Motor(&Serial3, 5, STEP5, DIR5, DEGREE_PER_STEP),
};

void processCommand(String cmd)
{
  cmd.trim();

  Serial.println("Received: " + cmd);

  if (cmd.startsWith("M") && cmd.length() > 3)
  {
    int motorId = cmd.charAt(1) - '0';
    Serial.println("ID: " + String(motorId));
    if (motorId >= NUM_MOTORS)
    {
      Serial.println("Invalid motor ID: " + String(motorId));
      return;
    }

    if (cmd == "M" + String(motorId) + "STOP")
    {
      motors[motorId].isRunning = false;
      motors[motorId].driver.moveAtVelocity(0);
    }
    else if (cmd.startsWith("M" + String(motorId) + "S"))
    {
      int speedStart = cmd.indexOf('S') + 1;
      int speedEnd = cmd.indexOf("CW") > 0 ? cmd.indexOf("CW") : cmd.indexOf("CCW");
      if (speedEnd == -1)
        return;

      int speed = cmd.substring(speedStart, speedEnd).toInt();
      bool isCW = cmd.indexOf("CCW") == -1;

      // digitalWrite(2, isCW);
      // analogWrite(3, map(speed, 0, 100, 0, 255));
      speed = map(speed, 0, 200, 100, 2000);
      motors[motorId].speed = speed;
      motors[motorId].isCW = isCW;
      motors[motorId].driver.moveAtVelocity(isCW ? speed : -speed);

      if (!motors[motorId].isRunning) {
        motors[motorId].isRunning = true;
      }
    }
    else if (cmd.startsWith("M" + String(motorId) + "A"))
    {
      int angleStart = cmd.indexOf('A') + 1;
      int angle = cmd.substring(angleStart).toInt();
      long steps = angle * motors[motorId].stepsPerDegree;
      motors[motorId].move_steps(steps, true);
      motors[motorId].isRunning = true;
    }
  }
}

void setup()
{
  Serial.begin(115200);
  ESP_PORT.begin(115200);

  for (int i = 0; i < NUM_MOTORS; i++)
  {
    motors[i].setup_driver(addresses[i]);
    delay(100);
    motors[i].set_initial_config();
    delay(100);
  }
}

void loop()
{
  while (ESP_PORT.available())
  {
    char c = ESP_PORT.read();
    uartBuffer += c;
    if (c == '\n')
    {
      processCommand(uartBuffer);
      uartBuffer = "";
    }
  }
}
