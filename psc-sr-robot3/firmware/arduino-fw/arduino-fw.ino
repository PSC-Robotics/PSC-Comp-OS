#include <Arduino.h>
#ifdef ARDUINO_ARCH_ESP32
#include "esp32-hal-periman.h"
#else
#include <Servo.h>
#endif
#include <Wire.h>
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
//
// ESP32 boards (version 9 and later): the ESP32, ESP32-S2, S3, C3, C6 and H2.
// Their pins are the GPIO numbers printed on the board. Pins that the chip's
// flash memory, PSRAM, USB or serial port use are refused, so a command can't
// crash the board or cut it off from the robot. The 'b' command lists the pins.
// On boards that plug in by the chip's own USB, such as the C3 Super Mini,
// build with Tools > USB CDC On Boot > Enabled.
//
// I2C (version 9 and later): the robot can use I2C devices, such as a PCA9685
// servo driver, on the board's own I2C pins (A4 and A5 on an Uno), or on any
// two free pins of an ESP32.

// We communicate with the Arduino at 115200 baud.
#define SERIAL_BAUD 115200

#define FW_VER 9

// The board's name, sent by the 'b' command (version 9 and later). On an ESP32
// the robot library uses the pin lists that follow it.
#if defined(CONFIG_IDF_TARGET_ESP32)
#define BOARD_NAME "esp32"
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
#define BOARD_NAME "esp32s2"
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
#define BOARD_NAME "esp32s3"
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
#define BOARD_NAME "esp32c3"
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
#define BOARD_NAME "esp32c6"
#elif defined(CONFIG_IDF_TARGET_ESP32H2)
#define BOARD_NAME "esp32h2"
#elif defined(ARDUINO_ARCH_ESP32)
#error "This ESP32 chip isn't supported: use an ESP32, ESP32-S2, S3, C3, C6 or H2"
#else
#define BOARD_NAME "arduino"
#endif

#if defined(ARDUINO_ARCH_ESP32) && defined(BOARD_HAS_PIN_REMAP) && !defined(BOARD_USES_HW_GPIO_NUMBERS)
#error "Set Tools > Pin Numbering to By GPIO number, so pins match the robot's"
#endif

#ifndef ARDUINO_USB_CDC_ON_BOOT
#define ARDUINO_USB_CDC_ON_BOOT 0
#endif

// The voltage that analogRead's full scale represents, in millivolts.
#if defined(ARDUINO_ARCH_SAM) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_MBED) || defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_ESP32)
#define ANALOG_REFERENCE_MV 3300
#else
#define ANALOG_REFERENCE_MV 5000
#endif

// Servos (version 7 and later), driven by Arduino's Servo library. On boards such as the Uno
// and Leonardo it uses timer 1, so PWM on pins 9 and 10 stops while any servo is attached.
#define SERVO_SLOTS 12
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

#ifdef ARDUINO_ARCH_ESP32
// The ESP32 has no Servo library built in, so servos use its LED PWM controller:
// 50 pulses a second, timed in 14-bit steps of the 20 ms period. The ESP32-C3 has
// 6 PWM channels, shared by servos and DC motors.
#define SERVO_PERIOD_US 20000UL
#define SERVO_RESOLUTION_BITS 14
class Servo {
 public:
  bool attach(int pin, int, int) {
    if (!ledcAttach(pin, 1000000UL / SERVO_PERIOD_US, SERVO_RESOLUTION_BITS)) return false;
    attached_pin = pin;
    return true;
  }
  void writeMicroseconds(int us) {
    ledcWrite(attached_pin, (uint32_t)us * ((1UL << SERVO_RESOLUTION_BITS) - 1) / SERVO_PERIOD_US);
  }
  void detach() {
    if (attached_pin < 0) return;
    ledcDetach(attached_pin);
    pinMode(attached_pin, INPUT);
    attached_pin = -1;
  }
 private:
  int attached_pin = -1;
};
#endif

Servo servos[SERVO_SLOTS];
int servo_pins[SERVO_SLOTS];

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

// I2C (version 9 and later), at 100kHz. A transfer sends or receives at most 32
// bytes, the size of the Uno's I2C buffer.
#define I2C_HZ 100000
#define I2C_MAX_BYTES 32
#define I2C_MIN_ADDRESS 0x03
#define I2C_MAX_ADDRESS 0x77
// Errors sent as "E:<number>", numbered as Wire.endTransmission numbers them.
#define I2C_NO_REPLY 2
#define I2C_DATA_REFUSED 3
#define I2C_NOT_STARTED 6
bool i2c_started = false;
int i2c_sda = -1;  // The pins the bus is on, by the library's numbering
int i2c_scl = -1;

#ifdef ARDUINO_ARCH_ESP32
bool in_range(int first, int pin, int last) {
  return pin >= first && pin <= last;
}

bool esp32_pin_reserved(int gpio) {
  // Pins the board itself uses: flash memory, PSRAM, USB, and the serial port to
  // the robot. Driving them would crash the board or cut it off.
#if defined(CONFIG_IDF_TARGET_ESP32)
  if (gpio == 1 || gpio == 3) return true;  // Serial, to the USB chip
  if (in_range(6, gpio, 11)) return true;   // Flash
  if ((gpio == 16 || gpio == 17) && psramFound()) return true;  // PSRAM on WROVER modules
#elif defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3)
  if (gpio == 19 || gpio == 20) return true;  // USB
  if (in_range(26, gpio, 32)) return true;    // Flash and PSRAM
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  // Octal flash or PSRAM
#if defined(CONFIG_ESPTOOLPY_OCT_FLASH)
  if (in_range(33, gpio, 37)) return true;
#else
  if (in_range(33, gpio, 37) && psramFound()) return true;
#endif
#endif
  if (!ARDUINO_USB_CDC_ON_BOOT && (gpio == 43 || gpio == 44)) return true;  // Serial
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  if (in_range(11, gpio, 17)) return true;  // Flash
  if (gpio == 18 || gpio == 19) return true;  // USB
  if (!ARDUINO_USB_CDC_ON_BOOT && (gpio == 20 || gpio == 21)) return true;  // Serial
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
  if (in_range(24, gpio, 30)) return true;  // Flash
  if (gpio == 12 || gpio == 13) return true;  // USB
  if (!ARDUINO_USB_CDC_ON_BOOT && (gpio == 16 || gpio == 17)) return true;  // Serial
#elif defined(CONFIG_IDF_TARGET_ESP32H2)
  if (in_range(15, gpio, 21)) return true;  // Flash
  if (gpio == 26 || gpio == 27) return true;  // USB
  if (!ARDUINO_USB_CDC_ON_BOOT && (gpio == 23 || gpio == 24)) return true;  // Serial
#endif
  return false;
}

bool esp32_pin_usable(int gpio) {
  return gpio >= 0 && gpio < SOC_GPIO_PIN_COUNT && GPIO_IS_VALID_GPIO(gpio) &&
         !esp32_pin_reserved(gpio);
}

bool esp32_pin_analog(int gpio) {
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  if (gpio == 5) return false;  // The C3's second ADC can't be used
#endif
  return esp32_pin_usable(gpio) && digitalPinToAnalogChannel(gpio) >= 0;
}

void print_pin_list(bool analog) {
  bool first = true;
  for (int gpio = 0; gpio < SOC_GPIO_PIN_COUNT; gpio++) {
    if (analog ? !esp32_pin_analog(gpio) : !esp32_pin_usable(gpio)) continue;
    if (!first) Serial.print(',');
    Serial.print(gpio);
    first = false;
  }
}
#endif

bool pin_in_range(int logical) {
  // Whether a pin number is one motors and servos can be given.
#ifdef ARDUINO_ARCH_ESP32
  return logical >= 0 && logical < SOC_GPIO_PIN_COUNT;
#else
  return logical >= 2 && logical <= 19;
#endif
}

int board_pin(int pin) {
  // Map the library's pin numbers to this board's pin numbers, or -1 if the
  // board doesn't have the pin. On an ESP32 they're the GPIO numbers.
#ifdef ARDUINO_ARCH_ESP32
  return esp32_pin_usable(pin) ? pin : -1;
#else
  if (pin >= 14 && pin <= 19) {
    return A0 + (pin - 14);
  }
  return pin;
#endif
}

bool pin_can_output(int pin) {
#ifdef ARDUINO_ARCH_ESP32
  return GPIO_IS_VALID_OUTPUT_GPIO(pin);
#else
  (void)pin;
  return true;
#endif
}

void refuse_pin(int logical) {
  Serial.print("NACK:Pin ");
  Serial.print(logical);
  Serial.print(" isn't on this board");
}

int output_pin(int logical) {
  // The board's pin for an output, or -1 after refusing it.
  int pin = board_pin(logical);
  if (pin < 0) {
    refuse_pin(logical);
    return -1;
  }
  if (!pin_can_output(pin)) {
    Serial.print("NACK:Pin ");
    Serial.print(logical);
    Serial.print(" can only be an input");
    return -1;
  }
  return pin;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
#ifdef ARDUINO_ARCH_ESP32
  // Readings from 0 to 1023, as on an Uno.
  analogReadResolution(10);
#endif
  for (int index = 0; index < SERVO_SLOTS; index++) {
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

int read_logical_pin() {
  // Convert the ASCII character to the library's pin number: a -> 0, b -> 1, etc.
  return (int)(wait_byte() - 'a');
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
  int logical = read_logical_pin();
  int pin = board_pin(logical);
  if (pin < 0) {
    refuse_pin(logical);
    return;
  }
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
  int logical = read_logical_pin();
  int pin = board_pin(logical);
  if (pin < 0) {
    refuse_pin(logical);
    return;
  }
#ifdef ARDUINO_ARCH_ESP32
  // The calibrated voltage, scaled so 1023 is ANALOG_REFERENCE_MV.
  long value = (long)analogReadMilliVolts(pin) * 1023 / ANALOG_REFERENCE_MV;
  if (value > 1023) value = 1023;
#else
  int value = analogRead(pin);
#endif
  Serial.print(value);
}

void command_write(int level) {
  int pin = output_pin(read_logical_pin());
  if (pin < 0) return;
  digitalWrite(pin, level);
}

void command_mode(int mode) {
  int logical = read_logical_pin();
  int pin = mode == OUTPUT ? output_pin(logical) : board_pin(logical);
  if (pin < 0) {
    if (mode != OUTPUT) refuse_pin(logical);
    return;
  }
  pinMode(pin, mode);
}

void command_ultrasound() {
  int pulse_logical = read_logical_pin();
  int echo_logical = read_logical_pin();
  int pulse = output_pin(pulse_logical);
  if (pulse < 0) return;
  int echo = board_pin(echo_logical);
  if (echo < 0) {
    refuse_pin(echo_logical);
    return;
  }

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

  if (!pin_in_range(step_logical) || !pin_in_range(direction_logical) ||
      step_logical == direction_logical || (direction != 0 && direction != 1) ||
      steps < 1 || steps > 99999 || step_delay_us < 2 || step_delay_us > 10000) {
    Serial.print("NACK:Invalid stepper parameters");
    return;
  }

  int step_pin = output_pin(step_logical);
  if (step_pin < 0) return;
  int direction_pin = output_pin(direction_logical);
  if (direction_pin < 0) return;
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

  if (!pin_in_range(logical) || duty < 0 || duty > 255) {
    Serial.print("NACK:Invalid PWM parameters");
    return;
  }

  int pin = output_pin(logical);
  if (pin < 0) return;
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
#ifdef ARDUINO_ARCH_ESP32
    if (perimanGetPinBus(pin, ESP32_BUS_TYPE_LEDC) == NULL) {
      Serial.print("NACK:No PWM channel free for pin ");
      Serial.print(logical);
      return;
    }
#endif
  }
  Serial.print("OK");
}

void command_servo() {
  // Send a servo pulses of this many microseconds, 50 times a second (version 7 and later).
  // A pulse of 0 stops the pulses, so the servo goes limp.
  int logical = wait_byte() - 'a';
  long pulse = read_fixed_number(4);

  if (!pin_in_range(logical) || pulse < 0 ||
      (pulse != 0 && (pulse < SERVO_MIN_US || pulse > SERVO_MAX_US))) {
    Serial.print("NACK:Invalid servo parameters");
    return;
  }

  int pin = output_pin(logical);
  if (pin < 0) return;
  int slot = -1;
  int free_slot = -1;
  for (int index = 0; index < SERVO_SLOTS; index++) {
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
#ifdef ARDUINO_ARCH_ESP32
    if (!servos[slot].attach(pin, SERVO_MIN_US, SERVO_MAX_US)) {
      Serial.print("NACK:No PWM channel free for a servo on pin ");
      Serial.print(logical);
      return;
    }
#else
    servos[slot].attach(pin, SERVO_MIN_US, SERVO_MAX_US);
#endif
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
  bool valid = pin_in_range(logical);
  switch (action) {
    case 'c':
      direction_logical = wait_byte() - 'a';
      number = read_fixed_number(7);
      valid = valid && pin_in_range(direction_logical) &&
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

  if (output_pin(logical) < 0) return;
  if (action == 'c' && output_pin(direction_logical) < 0) return;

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

// ---- I2C ----

int logical_pin(int pin) {
  // The library's number for one of this board's pins.
#ifndef ARDUINO_ARCH_ESP32
  for (int logical = 0; logical <= 19; logical++) {
    if (board_pin(logical) == pin) return logical;
  }
#endif
  return pin;
}

int hex_value(int character) {
  if (character >= '0' && character <= '9') return character - '0';
  if (character >= 'a' && character <= 'f') return character - 'a' + 10;
  return -1;
}

int read_hex_byte() {
  // Two lowercase hex digits, or -1 if they aren't.
  int high = hex_value(wait_byte());
  int low = hex_value(wait_byte());
  if (high < 0 || low < 0) return -1;
  return high * 16 + low;
}

void print_hex_byte(int value) {
  const char digits[] = "0123456789abcdef";
  Serial.print(digits[(value >> 4) & 15]);
  Serial.print(digits[value & 15]);
}

void i2c_begin() {
  // Start the bus on the board's own I2C pins, or on an ESP32 on two pins
  // that output_pin has accepted.
  int sda_logical = wait_byte() - 'a';
  int scl_logical = wait_byte() - 'a';
#ifdef ARDUINO_ARCH_ESP32
  if (sda_logical == scl_logical) {
    Serial.print("NACK:SDA and SCL must be different pins");
    return;
  }
  int sda = output_pin(sda_logical);
  if (sda < 0) return;
  int scl = output_pin(scl_logical);
  if (scl < 0) return;
  if (i2c_started && (sda_logical != i2c_sda || scl_logical != i2c_scl)) {
    Wire.end();
    i2c_started = false;
  }
  if (!i2c_started && !Wire.begin(sda, scl, I2C_HZ)) {
    Serial.print("NACK:Can't start I2C on pins ");
    Serial.print(sda_logical);
    Serial.print(" and ");
    Serial.print(scl_logical);
    return;
  }
#else
  if (sda_logical != logical_pin(SDA) || scl_logical != logical_pin(SCL)) {
    Serial.print("NACK:This board's I2C pins are ");
    Serial.print(logical_pin(SDA));
    Serial.print(" (SDA) and ");
    Serial.print(logical_pin(SCL));
    Serial.print(" (SCL)");
    return;
  }
  if (!i2c_started) {
    Wire.begin();
    Wire.setClock(I2C_HZ);
#ifdef WIRE_HAS_TIMEOUT
    // Give up on a transfer if a device holds the bus, instead of hanging.
    Wire.setWireTimeout(25000, true);
#endif
  }
#endif
  i2c_started = true;
  i2c_sda = sda_logical;
  i2c_scl = scl_logical;
  Serial.print("OK");
}

void i2c_transfer() {
  // Write bytes, then read bytes after a repeated start. The whole command is read
  // before it's checked, so a bad one can't leave bytes behind to be read as another.
  uint8_t data[I2C_MAX_BYTES];
  int address = read_hex_byte();
  int write_count = read_hex_byte();
  bool valid = address >= I2C_MIN_ADDRESS && address <= I2C_MAX_ADDRESS &&
               write_count >= 0 && write_count <= I2C_MAX_BYTES;
  for (int index = 0; index < write_count; index++) {
    int value = read_hex_byte();
    if (value < 0) {
      valid = false;
    } else if (index < I2C_MAX_BYTES) {
      data[index] = (uint8_t)value;
    }
  }
  int read_count = read_hex_byte();
  valid = valid && read_count >= 0 && read_count <= I2C_MAX_BYTES &&
          (write_count > 0 || read_count > 0);
  if (!valid) {
    Serial.print("NACK:Invalid I2C parameters");
    return;
  }
  if (!i2c_started) {
    Serial.print("E:");
    Serial.print(I2C_NOT_STARTED);
    return;
  }

  if (write_count > 0) {
    Wire.beginTransmission((uint8_t)address);
    Wire.write(data, (size_t)write_count);
    // Keep the bus for the read, if there is one.
    int error = Wire.endTransmission(read_count == 0);
    if (error != 0) {
      Serial.print("E:");
      Serial.print(error);
      return;
    }
  }
  if (read_count == 0) {
    Serial.print("OK");
    return;
  }
  int received = Wire.requestFrom((uint8_t)address, (uint8_t)read_count);
  if (received < read_count) {
    while (Wire.available()) Wire.read();
    Serial.print("E:");
    Serial.print(I2C_NO_REPLY);
    return;
  }
  Serial.print("R:");
  for (int index = 0; index < read_count; index++) {
    print_hex_byte(Wire.read());
  }
}

void i2c_find() {
  // The addresses that answer, in hex: "40,70". Stops at a fault on the bus.
  if (!i2c_started) {
    Serial.print("E:");
    Serial.print(I2C_NOT_STARTED);
    return;
  }
  bool first = true;
  for (int address = I2C_MIN_ADDRESS; address <= I2C_MAX_ADDRESS; address++) {
    Wire.beginTransmission((uint8_t)address);
    int error = Wire.endTransmission();
    if (error == 0) {
      if (!first) Serial.print(',');
      print_hex_byte(address);
      first = false;
    } else if (error != I2C_NO_REPLY && error != I2C_DATA_REFUSED) {
      Serial.print("E:");
      Serial.print(error);
      return;
    }
  }
}

void command_i2c() {
  // I2C (version 9 and later): c, then an action.
  //   p                    reply the board's own I2C pins: "<sda>,<scl>"
  //   b<sda><scl>          start the bus on those pins
  //   x<address><write count><bytes><read count>
  //                        write, then read; each number and byte is 2 hex digits.
  //                        Replies OK, R:<bytes in hex>, or E:<error>: 2 no reply at
  //                        the address, 3 data refused, 4 bus fault, 5 timed out,
  //                        6 not started
  //   f                    reply the addresses that answer, in hex: "40,70"
  int action = wait_byte();
  if (action == 'p') {
    Serial.print(logical_pin(SDA));
    Serial.print(',');
    Serial.print(logical_pin(SCL));
  } else if (action == 'b') {
    i2c_begin();
  } else if (action == 'x') {
    i2c_transfer();
  } else if (action == 'f') {
    i2c_find();
  } else {
    Serial.print("NACK:Invalid I2C parameters");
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
      case 'c':
        command_i2c();
        break;
      case 'v':
        Serial.print("SRcustom:");
        Serial.print(FW_VER);
        break;
      case 'm':
        // The analog reference voltage in millivolts (version 5 and later).
        Serial.print(ANALOG_REFERENCE_MV);
        break;
      case 'b':
        // The board's name (version 9 and later). An ESP32 adds its usable pins
        // and the pins it can read analog voltages on: "esp32c3:0,1,2:0,1".
        Serial.print(BOARD_NAME);
#ifdef ARDUINO_ARCH_ESP32
        Serial.print(':');
        print_pin_list(false);
        Serial.print(':');
        print_pin_list(true);
#endif
        break;
      default:
        // A problem here: we do not know how to handle the command!
        // Just ignore this for now.
        break;
    }
    Serial.print("\n");
  }
}
