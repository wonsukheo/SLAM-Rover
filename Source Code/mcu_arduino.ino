#include <Arduino.h>
#include <Sabertooth.h>
#include <Adafruit_NeoPixel.h>

// ================= CONFIGURATION CONSTANTS =================
namespace Config {
  // Serial & Timing
  constexpr unsigned long PI_BAUD_RATE       = 115200;
  constexpr unsigned long DRIVER_BAUD_RATE   = 9600;
  constexpr unsigned long CMD_TIMEOUT_MS     = 500;
  constexpr unsigned long CONTROL_PERIOD_MS  = 50;   // 20 Hz control & telemetry
  constexpr unsigned long SONAR_PING_MS      = 100;  // 100 ms per side = 200 ms full cycle
  constexpr unsigned long LED_BLINK_MS       = 500;

  // Kinematics & Motors
  constexpr float WHEEL_BASE_M               = 1.00f;
  constexpr float MAX_LINEAR_SPEED_MPS       = 2.15f;
  constexpr float VELOCITY_DEADBAND          = 0.001f;
  constexpr int   MAX_MOTOR_CMD              = 127;
  constexpr byte  FRONT_DRIVER_ADDR          = 130;
  constexpr byte  REAR_DRIVER_ADDR           = 128;

  // Ultrasonic
  constexpr unsigned long ECHO_TIMEOUT_US    = 12000; // ~2.0 meters max range
  constexpr float SPEED_OF_SOUND_CM_US       = 0.0343f;

  // LED Strip
  constexpr byte LED_PIN                     = 21;
  constexpr int  NUM_LEDS                    = 30;
  constexpr byte LED_BRIGHTNESS              = 100;
}

// ================= DATA STRUCTURES =========================
enum LedMode {
  LED_IDLE_RED = 0,
  LED_ACTIVE_BLUE = 1,
  LED_EXPLORE_BLUE = 2
};

struct WheelEncoder {
  const byte pinA;
  const byte pinB;
  const int8_t dirMultiplier; // +1 for left wheels, -1 for mirrored right wheels
  int32_t ticks;

  void begin() {
    ticks = 0;
    pinMode(pinA, INPUT_PULLUP); // act-low encoder input                                        
    pinMode(pinB, INPUT_PULLUP);
    enableHardwareFilter(pinA);
    enableHardwareFilter(pinB);
  }

  void handleInterrupt() {
    ticks += (digitalRead(pinB) == LOW) ? dirMultiplier : -dirMultiplier;
  }

  // Configures Arduino Due's SAM3X8E hardware glitch filter to reject high-frequency motor noise on encoder pins
  static void enableHardwareFilter(byte pin) {
    g_APinDescription[pin].pPort->PIO_IFER  = g_APinDescription[pin].ulPin;     // Enable input glitch filter
    g_APinDescription[pin].pPort->PIO_DIFSR = g_APinDescription[pin].ulPin;     // Select slow-clock debouncing filter
  }
  
};

struct UltrasonicSensor {
  const byte trigPin;
  const byte echoPin;
  unsigned long startTimeUs;
  unsigned long durationUs;
  bool ready;
  float distanceCm;

  void begin() {
    startTimeUs = 0;
    durationUs = 0;
    ready = false;
    distanceCm = -1.0f;
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);
  }

  void trigger() {
    ready = false;
    digitalWrite(trigPin, LOW);   // 1. Force pin LOW first (clean baseline)
    delayMicroseconds(2);          //    Wait 2 us to ensure a clean LOW state
    digitalWrite(trigPin, HIGH);  // 2. Pull pin HIGH to start the trigger pulse
    delayMicroseconds(10);         //    Hold HIGH for 10 us (sensor's required trigger width)
    digitalWrite(trigPin, LOW);   // 3. Drop back to LOW to finish the pulse
    startTimeUs = micros();
  }

  void handleEchoInterrupt() {
    if (digitalRead(echoPin) == HIGH) {
      startTimeUs = micros();
    } else {
      durationUs = micros() - startTimeUs;
      ready = true;
    }
  }

  void update() {
    if (!ready && (micros() - startTimeUs > Config::ECHO_TIMEOUT_US)) {
      distanceCm = -1.0f;
    } else if (ready) {
      distanceCm = (durationUs * Config::SPEED_OF_SOUND_CM_US) / 2.0f;  // PHY1 :)
      ready = false;
    }
  }
};

// ================= HARDWARE INSTANCES ======================
Adafruit_NeoPixel strip(Config::NUM_LEDS, Config::LED_PIN, NEO_GRB + NEO_KHZ800);
Sabertooth frontDriver(Config::FRONT_DRIVER_ADDR, Serial1);
Sabertooth rearDriver(Config::REAR_DRIVER_ADDR, Serial1);

WheelEncoder encFL = {2,  4,  1};
WheelEncoder encFR = {3,  5, -1};
WheelEncoder encRL = {10, 11, 1};
WheelEncoder encRR = {12, 13, -1};

UltrasonicSensor sonarLeft  = {58, 59};
UltrasonicSensor sonarRight = {54, 55};

// ================= ISR WRAPPERS ============================
void isrFL() { encFL.handleInterrupt(); }
void isrFR() { encFR.handleInterrupt(); }
void isrRL() { encRL.handleInterrupt(); }
void isrRR() { encRR.handleInterrupt(); }

void isrEchoLeft()  { sonarLeft.handleEchoInterrupt(); }
void isrEchoRight() { sonarRight.handleEchoInterrupt(); }

// ================= STATE VARIABLES =========================
LedMode currentLedMode          = LED_IDLE_RED;
bool ledTogglePhase             = false;
unsigned long lastLedToggleMs   = 0;

float targetSpeedLeft           = 0.0f;
float targetSpeedRight          = 0.0f;
unsigned long lastCmdTimeMs     = 0;

char rxBuffer[64];
byte rxIndex = 0;

// ================= LED HELPERS =============================
void setStripSolid(uint32_t color) {
  for (int i = 0; i < Config::NUM_LEDS; i++) {
    strip.setPixelColor(i, color);
  }
  strip.show();
}

void updateAlternatingBlue() {
  uint32_t blue = strip.Color(0, 255, 0);
  uint32_t off  = strip.Color(0, 0, 0);

  for (int i = 0; i < Config::NUM_LEDS; i++) {
    strip.setPixelColor(i, ((i % 2 == 0) == ledTogglePhase) ? blue : off);
  }
  strip.show();
  ledTogglePhase = !ledTogglePhase;
}

void setLedMode(int mode) {
  currentLedMode = static_cast<LedMode>(mode);
  ledTogglePhase = false;

  switch (currentLedMode) {
    case LED_IDLE_RED:
      setStripSolid(strip.Color(255, 0, 0));
      break;
    case LED_ACTIVE_BLUE:
      setStripSolid(strip.Color(0, 255, 0));
      break;
    case LED_EXPLORE_BLUE:
      updateAlternatingBlue();
      lastLedToggleMs = millis();
      break;
    default:
      setStripSolid(strip.Color(0, 0, 0));
      break;
  }
}

// ================= MOTOR & ODOMETRY HELPERS ================
void setMotors(int leftPower, int rightPower) {
  leftPower  = constrain(leftPower,  -Config::MAX_MOTOR_CMD, Config::MAX_MOTOR_CMD);
  rightPower = constrain(rightPower, -Config::MAX_MOTOR_CMD, Config::MAX_MOTOR_CMD);

  frontDriver.motor(1, leftPower);
  frontDriver.motor(2, rightPower);
  rearDriver.motor(1, leftPower);
  rearDriver.motor(2, rightPower);
}

void stopMotors() {
  setMotors(0, 0);
}

void getAveragedTicks(long &outLeft, long &outRight) {
  noInterrupts(); // 1. Pause all interrupts (lock the variables)
  long fl = encFL.ticks, rl = encRL.ticks;
  long fr = encFR.ticks, rr = encRR.ticks;
  interrupts();   // 2. Resume all interrupts immediately (unlock)

  outLeft  = (fl + rl) / 2;
  outRight = (fr + rr) / 2;
}

// ================= SERIAL COMMUNICATION ====================

// Parses completed command strings received from the Raspberry Pi
void parseCommand(const char* cmd) {
  // Velocity command format: "v <linear_x> <angular_z>"
  if (cmd[0] == 'v') {
    char* endPtr;
    // strtod: Extract linear velocity (m/s) and angular velocity (rad/s) as floating-point numbers
    float linearX  = strtod(cmd + 1, &endPtr);
    float angularZ = strtod(endPtr, nullptr);

    lastCmdTimeMs = millis();
    // Deadband check: if commanded velocities are near zero, stop immediately
    if (fabs(linearX) < Config::VELOCITY_DEADBAND && fabs(angularZ) < Config::VELOCITY_DEADBAND) {
      targetSpeedLeft  = 0.0f;
      targetSpeedRight = 0.0f;
      stopMotors();
      return;
    }
    // Differential-drive inverse kinematics: convert chassis (v, omega) into left/right wheel speeds
    float halfTrack  = (angularZ * Config::WHEEL_BASE_M) / 2.0f;
    targetSpeedRight = linearX + halfTrack;
    targetSpeedLeft  = linearX - halfTrack;
    
  } 
  // Color/LED mode command format: "c <mode>"
  else if (cmd[0] == 'c') {
    // Convert number after 'c' to integer
    setLedMode(atoi(cmd + 1));
  }
}
// Non-blocking serial reader: builds a line character-by-character until newline ('\n' or '\r')
void pollSerial() {
  // only runs if bytes are already sitting in h/w buffer
  // if nothing arrived, it skips in ns
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    if (c == '\n' || c == '\r') {
      if (rxIndex > 0) {
        rxBuffer[rxIndex] = '\0';
        parseCommand(rxBuffer);
        rxIndex = 0;
      }
    } else if (rxIndex < sizeof(rxBuffer) - 1) {
      rxBuffer[rxIndex++] = c;
    }
  }
}
// Send Odometry & Sensor Data to Raspberry Pi
void sendTelemetry() {
  long leftTicks, rightTicks;
  getAveragedTicks(leftTicks, rightTicks);
  // Send averaged wheel encoder ticks: "e <left_ticks> <right_ticks>"
  Serial.print("e ");
  Serial.print(leftTicks);
  Serial.print(' ');
  Serial.println(rightTicks);
  // Send latest ultrasonic distances in cm: "u <left_cm> <right_cm>"
  Serial.print("u ");
  Serial.print(sonarLeft.distanceCm);
  Serial.print(' ');
  Serial.println(sonarRight.distanceCm);
}

// ================= ULTRASONIC SCHEDULER ====================
void updateUltrasonics(unsigned long nowMs) {
  sonarLeft.update();
  sonarRight.update();

  // Stagger left and right triggers every 100 ms to prevent acoustic crosstalk
  static unsigned long lastPingMs = 0;
  static bool pingLeftNext = true;

  if (nowMs - lastPingMs >= Config::SONAR_PING_MS) {
    lastPingMs = nowMs;
    if (pingLeftNext) {
      sonarLeft.trigger();
    } else {
      sonarRight.trigger();
    }
    pingLeftNext = !pingLeftNext;
  }
}

// ================= ARDUINO LIFECYCLE =======================
void setup() {
  Serial.begin(115200);   // USB Serial link to Raspberry Pi (high speed for telemetry/commands)
  Serial.setTimeout(5);   // Short timeout to prevent blocking if string functions are ever used
  Serial1.begin(9600);    // Hardware UART1 link to Sabertooth motor drivers

  delay(2000);            // Wait 2 sec for Sabertooth drivers to power up and stabilize
  frontDriver.autobaud(); // Send 0xAA character so Front Sabertooth locks onto 9600 baud
  rearDriver.autobaud();  // Send 0xAA 
  stopMotors();        // Ensure rover starts completely stationary;
  
  // Configure all 8 encoder inputs with internal pull-up resistors (prevents floating pins)
  // Enable hardware noise filtering on all 8 encoder pins
  // Attach hardware interrupts to count encoder pulses on every falling edge of Channel A  
  encFL.begin();
  encFR.begin();
  encRL.begin();
  encRR.begin();
  attachInterrupt(digitalPinToInterrupt(encFL.pinA), isrFL, FALLING);
  attachInterrupt(digitalPinToInterrupt(encFR.pinA), isrFR, FALLING);
  attachInterrupt(digitalPinToInterrupt(encRL.pinA), isrRL, FALLING);
  attachInterrupt(digitalPinToInterrupt(encRR.pinA), isrRR, FALLING);
  // Configure ultrasonic trigger pins as outputs and echo pins as inputs
  // Attach hardware interrupts to measure ultrasonic echo pulse width on both rising and falling edges
  sonarLeft.begin();
  sonarRight.begin();
  attachInterrupt(digitalPinToInterrupt(sonarLeft.echoPin),  isrEchoLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(sonarRight.echoPin), isrEchoRight, CHANGE);

  strip.begin();
  strip.setBrightness(Config::LED_BRIGHTNESS);
  setLedMode(LED_IDLE_RED);
}

void loop() {
  unsigned long now = millis(); // Snapshot current uptime in milliseconds for task scheduling
  // 1. Process incoming serial data from Raspberry Pi
  pollSerial();
  // 2. Process non-blocking ultrasonic sensors
  updateUltrasonics(now);

  // 3. 500ms Safety Watchdog Timeout: zero out speeds if Pi stops sending velocity update
  if (now - lastCmdTimeMs > Config::CMD_TIMEOUT_MS) {
    targetSpeedLeft  = 0.0f;
    targetSpeedRight = 0.0f;
  }

  // 4. Rate-Limited Motor Drive (20 Hz / every 50 ms)
  static unsigned long lastControlMs = 0;
  if (now - lastControlMs >= Config::CONTROL_PERIOD_MS) {
    lastControlMs = now;

    int cmdL = static_cast<int>((targetSpeedLeft  / Config::MAX_LINEAR_SPEED_MPS) * Config::MAX_MOTOR_CMD);
    int cmdR = static_cast<int>((targetSpeedRight / Config::MAX_LINEAR_SPEED_MPS) * Config::MAX_MOTOR_CMD);
    setMotors(cmdL, cmdR);
    // 5. Send Odometry & Sensor Data to Raspberry Pi
    sendTelemetry();
  }

  // LED animation loop
  if (currentLedMode == LED_EXPLORE_BLUE && (now - lastLedToggleMs >= Config::LED_BLINK_MS)) {
    lastLedToggleMs = now;
    updateAlternatingBlue();
  }
}
