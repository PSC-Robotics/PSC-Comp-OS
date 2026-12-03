#include <Arduino.h>
#include <Servo.h>
#include <limits.h>
#include <math.h>

// PSC Robotics Arduino firmware.
//
// Works on Arduino boards whose `Serial` port is the USB port the robot is
// plugged into: Uno (R3 and R4), Nano, Nano Every, Mega 2560, Leonardo,
// Micro, Due (Programming Port), Zero (Programming Port), Nano 33 IoT and
// MKR boards.
//
// The robot library numbers pins like an Uno: 0-13 are digital pins and
// 14-19 are A0-A5. Pins 14-19 are mapped to the board's own A0-A5, which are
// numbered differently on boards such as the Mega, Due and Leonardo.

// We communicate with the Arduino at 115200 baud.
#define SERIAL_BAUD 115200

#define FW_VER 8

// The voltage that analogRead's full scale represents, in millivolts.
#if defined(ARDUINO_ARCH_SAM) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_MBED) || defined(ARDUINO_ARCH_RP2040)
#define ANALOG_REFERENCE_MV 3300
#else
#define ANALOG_REFERENCE_MV 5000
#endif

// Servos (version 7 and later), driven by Arduino's Servo library. On boards such as the Uno
// and Leonardo it uses timer 1, so PWM on pins 9 and 10 stops while any servo is attached.
#define MAX_SERVOS 12
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500
Servo servos[MAX_SERVOS];
int servo_pins[MAX_SERVOS];

// Stepper motors that move in the background (version 8 and later). Each one is
// stepped from loop(), timed with micros(), so several move at once and commands
// are answered straight away. Speeds are in steps per second.
#define MAX_STEPPERS 4
#define STEPPER_MAX_SPEED 20000
#define STEPPER_MAX_ACCEL 1000000
// Stop the steppers if the robot sends nothing for this long while they move,
// for example if the USB cable comes out or the robot's code is killed.
#define STEPPER_WATCHDOG_MS 2000
#define MODE_IDLE 0
#define MODE_MOVE 1
#define MODE_SPEED 2

struct BackgroundStepper {
  int logical;           // Uno-style step pin number, or -1 for a free slot
  int step_pin;
  int direction_pin;
  int direction;         // The direction pin's level: 1 high, 0 low, -1 not set yet
  int mode;
  long position;
  long target;           // Where a move is going
  float top;             // A move's top speed
  float target_speed;    // The speed asked for, in MODE_SPEED; negative is backwards
  float accel;           // 0: start and stop at full speed
  float v;               // The current speed; negative is backwards
  unsigned long last_us; // When the last step was
  unsigned long interval_us;  // Time from the last step to the next
};
BackgroundStepper steppers[MAX_STEPPERS];
unsigned long last_command_ms = 0;

int board_pin(int pin) {
  // Map the library's Uno-style pin numbers to this board's pin numbers.
  if (pin >= 14 && pin <= 19) {
    return A0 + (pin - 14);
  }
  return pin;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  for (int index = 0; index < MAX_SERVOS; index++) {
    servo_pins[index] = -1;
  }
  for (int index = 0; index < MAX_STEPPERS; index++) {
    steppers[index].logical = -1;
  }
}

// ---- Background steppers ----

float ramp(float v, float want, float accel) {
  // The speed for the next step, changing from v toward want by one step's worth.
  if (v == 0 || (want != 0 && (v > 0) == (want > 0) && fabs(want) > fabs(v))) {
    // Starting, or speeding up: v^2 = u^2 + 2as, with s one step
    float sign = (v == 0) ? want : v;
    float speed = sqrt(v * v + 2 * accel);
    if (speed > fabs(want)) speed = fabs(want);
    return sign < 0 ? -speed : speed;
  }
  // Slowing down, to |want| in the same direction, or to a stop
  float floor_speed = (want != 0 && (v > 0) == (want > 0)) ? fabs(want) : 0;
  float squared = v * v - 2 * accel;
  // Speeds below sqrt(accel) count as stopped: rounding can leave a tiny speed that
  // would wait seconds for its next step.
  float speed = squared > accel ? sqrt(squared) : 0;
  if (speed < floor_speed) speed = floor_speed;
  if (speed <= 0) return 0;
  return v < 0 ? -speed : speed;
}

float plan_step(BackgroundStepper &s) {
  // The speed of the next step, or 0 when the motor should stop.
  if (s.mode == MODE_SPEED) {
    if (s.accel <= 0) return s.target_speed;
    float speed = ramp(s.v, s.target_speed, s.accel);
    if (speed == 0 && s.target_speed != 0) {
      speed = ramp(0, s.target_speed, s.accel);  // Stopped while reversing: set off
    }
    return speed;
  }
  long to_go = s.target - s.position;
  if (s.accel <= 0) {
    if (to_go == 0) return 0;
    return to_go > 0 ? s.top : -s.top;
  }
  float start = sqrt(2 * s.accel);
  if (start > s.top) start = s.top;
  // Arriving, slowed down: within one step's worth of slowing from a stop
  if (to_go == 0 && (fabs(s.v) <= start || s.v * s.v <= 4 * s.accel)) return 0;
  float want;
  if (to_go == 0 || (s.v != 0 && (s.v > 0) != (to_go > 0))) {
    want = 0;  // Going the wrong way, or past the end: slow down first
  } else if (s.v * s.v / (2 * s.accel) > labs(to_go) - 2) {
    // Close enough to the end to start slowing down. The margin of a step makes sure
    // it never arrives too fast and overshoots, despite rounding.
    want = 0;
  } else {
    want = to_go > 0 ? s.top : -s.top;
  }
  float speed = ramp(s.v, want, s.accel);
  if (speed == 0 && to_go != 0) {
    speed = to_go > 0 ? start : -start;  // Keep creeping until the end
  }
  return speed;
}

void stop_stepper(BackgroundStepper &s) {
  s.mode = MODE_IDLE;
  s.v = 0;
  s.interval_us = 0;
}

void run_steppers() {
  bool moving = false;
  for (int index = 0; index < MAX_STEPPERS; index++) {
    BackgroundStepper &s = steppers[index];
    if (s.logical < 0 || s.mode == MODE_IDLE) continue;
    moving = true;
    unsigned long now = micros();
    if (s.interval_us != 0 && now - s.last_us < s.interval_us) continue;
    float speed = plan_step(s);
    if (speed == 0) {
      stop_stepper(s);
      continue;
    }
    int direction = speed > 0 ? 1 : 0;
    if (direction != s.direction) {
      digitalWrite(s.direction_pin, direction ? HIGH : LOW);
      s.direction = direction;
      delayMicroseconds(5);
    }
    digitalWrite(s.step_pin, HIGH);
    delayMicroseconds(2);
    digitalWrite(s.step_pin, LOW);
    s.position += direction ? 1 : -1;
    s.v = speed;
    s.last_us = now;
    s.interval_us = (unsigned long)(1000000.0 / fabs(speed));
  }
  if (moving && millis() - last_command_ms > STEPPER_WATCHDOG_MS) {
    for (int index = 0; index < MAX_STEPPERS; index++) {
      stop_stepper(steppers[index]);
    }
  }
}

int wait_byte() {
  // Wait for the next byte of a command, keeping the steppers moving meanwhile.
  while (!Serial.available()) {
    run_steppers();
  }
  last_command_ms = millis();
  return Serial.read();
}

int read_pin() {
  // Convert the ASCII character to a pin number.
  // a -> 0, b -> 1, c -> 2, etc. A0-A5 (14-19) become this board's A0-A5.
  int pin = wait_byte();
  return board_pin((int)(pin - 'a'));
}

long read_fixed_number(int digits) {
  long value = 0;
  for (int index = 0; index < digits; index++) {
    int character = wait_byte();
    if (character < '0' || character > '9') {
      value = -1;
    } else if (value >= 0) {
      value = (value * 10) + (character - '0');
    }
  }
  return value;
}

void command_read() {
  int pin = read_pin();
  // Read from the expected pin.
  int level = digitalRead(pin);
  // Send back the result indicator.
  if (level == HIGH) {
    Serial.write('h');
  } else {
    Serial.write('l');
  }
}

void command_analog_read() {
  int pin = read_pin();
  int value = analogRead(pin);
  Serial.print(value);
}

void command_write(int level) {
  int pin = read_pin();
  digitalWrite(pin, level);
}

void command_mode(int mode) {
  int pin = read_pin();
  pinMode(pin, mode);
}

void command_ultrasound() {
  int pulse = read_pin();
  int echo = read_pin();

  // config pins to correct modes
  pinMode(pulse, OUTPUT);
  pinMode(echo, INPUT);

  // provide pulse to trigger reading
  digitalWrite(pulse, LOW);
  delayMicroseconds(2);
  digitalWrite(pulse, HIGH);
  delayMicroseconds(5);
  digitalWrite(pulse, LOW);

  // measure the echo time on the echo pin
  long duration = pulseIn(echo, HIGH, 60000);
  Serial.print(microsecondsToMm(duration));
}

void command_stepper_move() {
  int step_logical = wait_byte() - 'a';
  int direction_logical = wait_byte() - 'a';
  int direction = read_fixed_number(1);
  long steps = read_fixed_number(5);
  long step_delay_us = read_fixed_number(5);

  if (step_logical < 2 || step_logical > 19 || direction_logical < 2 || direction_logical > 19 ||
      step_logical == direction_logical || (direction != 0 && direction != 1) ||
      steps < 1 || steps > 99999 || step_delay_us < 2 || step_delay_us > 10000) {
    Serial.print("NACK:Invalid stepper parameters");
    return;
  }

  int step_pin = board_pin(step_logical);
  int direction_pin = board_pin(direction_logical);
  pinMode(step_pin, OUTPUT);
  pinMode(direction_pin, OUTPUT);
  digitalWrite(direction_pin, direction == 1 ? HIGH : LOW);

  for (long step = 0; step < steps; step++) {
    digitalWrite(step_pin, HIGH);
    delayMicroseconds(2);
    digitalWrite(step_pin, LOW);
    delayMicroseconds(step_delay_us);
  }
  Serial.print("OK");
}

void command_pwm_write() {
  // Set a pin's PWM duty cycle, from 0 (always low) to 255 (always high), for
  // DC motor drivers such as the DRV8871 (version 6 and later).
  int logical = wait_byte() - 'a';
  long duty = read_fixed_number(3);

  if (logical < 2 || logical > 19 || duty < 0 || duty > 255) {
    Serial.print("NACK:Invalid PWM parameters");
    return;
  }

  int pin = board_pin(logical);
#ifdef digitalPinHasPWM
  if (duty != 0 && duty != 255 && !digitalPinHasPWM(pin)) {
    Serial.print("NACK:Pin ");
    Serial.print(logical);
    Serial.print(" does not support PWM");
    return;
  }
#endif

  pinMode(pin, OUTPUT);
  if (duty == 0) {
    digitalWrite(pin, LOW);  // Also turns off any PWM on the pin
  } else if (duty == 255) {
    digitalWrite(pin, HIGH);
  } else {
    analogWrite(pin, (int)duty);
  }
  Serial.print("OK");
}

void command_servo() {
  // Send a servo pulses of this many microseconds, 50 times a second (version 7 and later).
  // A pulse of 0 stops the pulses, so the servo goes limp.
  int logical = wait_byte() - 'a';
  long pulse = read_fixed_number(4);

  if (logical < 2 || logical > 19 || pulse < 0 ||
      (pulse != 0 && (pulse < SERVO_MIN_US || pulse > SERVO_MAX_US))) {
    Serial.print("NACK:Invalid servo parameters");
    return;
  }

  int pin = board_pin(logical);
  int slot = -1;
  int free_slot = -1;
  for (int index = 0; index < MAX_SERVOS; index++) {
    if (servo_pins[index] == pin) {
      slot = index;
    } else if (servo_pins[index] < 0 && free_slot < 0) {
      free_slot = index;
    }
  }

  if (pulse == 0) {
    if (slot >= 0) {
      servos[slot].detach();
      servo_pins[slot] = -1;
    }
    Serial.print("OK");
    return;
  }
  if (slot < 0) {
    if (free_slot < 0) {
      Serial.print("NACK:Too many servos");
      return;
    }
    slot = free_slot;
    servos[slot].attach(pin, SERVO_MIN_US, SERVO_MAX_US);
    servo_pins[slot] = pin;
  }
  servos[slot].writeMicroseconds((int)pulse);
  Serial.print("OK");
}

int find_stepper(int logical) {
  for (int index = 0; index < MAX_STEPPERS; index++) {
    if (steppers[index].logical == logical) return index;
  }
  return -1;
}

long read_signed_number(int digits) {
  // A sign ('+' or '-') then a fixed number of digits. Returns LONG_MIN if invalid.
  int sign = wait_byte();
  long value = read_fixed_number(digits);
  if (value < 0 || (sign != '+' && sign != '-')) return LONG_MIN;
  return sign == '-' ? -value : value;
}

void command_stepper() {
  // Background steppers (version 8 and later): t, then an action, then the step pin.
  //   c<step><dir><7-digit acceleration, 0 for none>  set up a stepper
  //   m<step><+/-><9-digit target><5-digit speed>       move to a position
  //   s<step><+/-><5-digit speed>                        turn at a speed (0 stops)
  //   p<step><+/-><9-digit position>                     set the position while stopped
  //   q<step>                                            reply position,moving,speed
  //   k<step>                                            stop straight away
  // The whole command is read before it's checked, so a bad one can't leave bytes
  // behind to be read as another command.
  int action = wait_byte();
  int logical = wait_byte() - 'a';
  int direction_logical = 0;
  long number = 0;
  long speed = 0;
  bool valid = logical >= 2 && logical <= 19;
  switch (action) {
    case 'c':
      direction_logical = wait_byte() - 'a';
      number = read_fixed_number(7);
      valid = valid && direction_logical >= 2 && direction_logical <= 19 &&
              direction_logical != logical && number >= 0 && number <= STEPPER_MAX_ACCEL;
      break;
    case 'm':
      number = read_signed_number(9);
      speed = read_fixed_number(5);
      valid = valid && number != LONG_MIN && speed >= 1 && speed <= STEPPER_MAX_SPEED;
      break;
    case 's':
      speed = read_signed_number(5);
      valid = valid && speed != LONG_MIN && labs(speed) <= STEPPER_MAX_SPEED;
      break;
    case 'p':
      number = read_signed_number(9);
      valid = valid && number != LONG_MIN;
      break;
    case 'q':
    case 'k':
      break;
    default:
      valid = false;
  }
  if (!valid) {
    Serial.print("NACK:Invalid stepper parameters");
    return;
  }

  int index = find_stepper(logical);
  if (action == 'c') {
    if (index < 0) {
      index = find_stepper(-1);
      if (index < 0) {
        Serial.print("NACK:Too many steppers");
        return;
      }
      BackgroundStepper &s = steppers[index];
      s.logical = logical;
      s.step_pin = board_pin(logical);
      s.direction_pin = board_pin(direction_logical);
      s.direction = -1;
      s.position = 0;
      stop_stepper(s);
      pinMode(s.step_pin, OUTPUT);
      pinMode(s.direction_pin, OUTPUT);
      digitalWrite(s.step_pin, LOW);
    }
    steppers[index].accel = (float)number;
    Serial.print("OK");
    return;
  }
  if (index < 0) {
    Serial.print("NACK:Stepper not set up");
    return;
  }

  BackgroundStepper &s = steppers[index];
  if (action == 'm') {
    s.target = number;
    s.top = (float)speed;
    if (s.mode != MODE_IDLE || number != s.position) s.mode = MODE_MOVE;
    Serial.print("OK");
  } else if (action == 's') {
    if (speed != 0 || s.mode != MODE_IDLE) {
      s.mode = MODE_SPEED;
      s.target_speed = (float)speed;
    }
    Serial.print("OK");
  } else if (action == 'p') {
    if (s.mode != MODE_IDLE) {
      Serial.print("NACK:Moving");
      return;
    }
    s.position = number;
    Serial.print("OK");
  } else if (action == 'q') {
    Serial.print(s.position);
    Serial.print(',');
    Serial.print(s.mode != MODE_IDLE ? 1 : 0);
    Serial.print(',');
    Serial.print((long)s.v);
  } else {  // 'k'
    stop_stepper(s);
    Serial.print("OK");
  }
}

long microsecondsToMm(long microseconds) {
  // The speed of sound is 340 m/s or 29 microseconds per centimeter.
  // The ping travels out and back, so to find the distance we need half
  // 10 x (us / 29 / 2)
  return (5 * microseconds / 29);
}

void loop() {
  run_steppers();
  // Fetch all commands that are in the buffer
  while (Serial.available()) {
    int selected_command = Serial.read();
    last_command_ms = millis();
    // Do something different based on what we got:
    switch (selected_command) {
      case 'a':
        command_analog_read();
        break;
      case 'r':
        command_read();
        break;
      case 'l':
        command_write(LOW);
        break;
      case 'h':
        command_write(HIGH);
        break;
      case 'i':
        command_mode(INPUT);
        break;
      case 'o':
        command_mode(OUTPUT);
        break;
      case 'p':
        command_mode(INPUT_PULLUP);
        break;
      case 'u':
        command_ultrasound();
        break;
      case 's':
        command_stepper_move();
        break;
      case 'w':
        command_pwm_write();
        break;
      case 'e':
        command_servo();
        break;
      case 't':
        command_stepper();
        break;
      case 'v':
        Serial.print("SRcustom:");
        Serial.print(FW_VER);
        break;
      case 'm':
        // The analog reference voltage in millivolts (version 5 and later).
        Serial.print(ANALOG_REFERENCE_MV);
        break;
      default:
        // A problem here: we do not know how to handle the command!
        // Just ignore this for now.
        break;
    }
    Serial.print("\n");
  }
}
