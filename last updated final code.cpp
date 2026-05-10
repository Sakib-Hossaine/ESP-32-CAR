#include <WiFi.h>
#include <WebServer.h>
#include <DHT.h>        // Add DHT sensor library
#include <ESP32Servo.h> // Add ESP32 Servo library

// ========== WiFi AP Settings ==========
const char* apSsid     = "ESP32_Car";
const char* apPassword = "12345678";

// ========== Web server ==========
WebServer server(80);

// ========== Motor Pins (L298N) ==========
#define IN1 14   // Left motor
#define IN2 27
#define IN3 26   // Right motor
#define IN4 25

// PWM enable pins (connect L298N ENA -> ENA_PIN, ENB -> ENB_PIN)
#define ENA_PIN 32
#define ENB_PIN 33

// ledc PWM channels and settings
const int PWM_FREQ = 20000;   // 20 kHz
const int PWM_RES  = 8;       // 8-bit resolution (0-255)
const int CH_A = 0;           // channel for ENA
const int CH_B = 1;           // channel for ENB

// Speed values (0-255)
uint8_t manualSpeed = 230;    // manual control speed (high)
uint8_t autoSpeed   = 220;    // obstacle-avoidance speed (lower)

/* ---------- rest of pins ---------- */
// Ultrasonic Sensor
#define TRIG_PIN 21
#define ECHO_PIN 19

// ========== NEW: DHT11 Sensor ==========
#define DHT_PIN 13
#define DHT_TYPE DHT11
DHT dht(DHT_PIN, DHT_TYPE);
float currentTemperature = 0.0;
float currentHumidity = 0.0;
unsigned long lastDHTRead = 0;
const unsigned long DHT_READ_INTERVAL = 2000; // Read every 2 seconds

// ========== NEW: Servo Motor ==========
#define SERVO_PIN 18
Servo fireServo;
int servoCurrentPos = 30;     // Start position at 30 degrees
int servoTargetPos = 120;      // Target position at 120 degrees
bool servoMovingForward = true;
unsigned long lastServoMove = 0;
const unsigned long SERVO_MOVE_DELAY = 15; // Small delay for smooth movement
bool servoActive = false;

// ========== Control and Mode Flags ==========
bool forwardCmd = false;
bool backCmd    = false;
bool leftCmd    = false;
bool rightCmd   = false;

bool obstacleMode = false;   // false = manual, true = auto obstacle mode

// Obstacle avoiding state machine
enum AutoState {
  AUTO_IDLE,
  AUTO_FORWARD,
  AUTO_BACKWARD,
  AUTO_TURN
};

AutoState autoState = AUTO_IDLE;
unsigned long autoStateStart = 0;
bool turnLeftNext = true;   // alternate turn direction

// Timings (ms) for auto mode
const unsigned long BACK_TIME = 600;
const unsigned long TURN_TIME = 700;

// Distance threshold (cm)
const float OBSTACLE_DIST_CM = 20.0;

// ========== Flame Sensor and Relay ==========
#define FLAME_LEFT_PIN  34   // Left flame sensor
#define FLAME_Middle_IR 36
#define FLAME_RIGHT_PIN 35   // Right flame sensor
#define RELAY_PIN       4

// Fire detection state
bool fireDetected = false;
bool pumpActive = false;
unsigned long fireDetectionTime = 0;
unsigned long pumpStartTime = 0;
const unsigned long PUMP_DURATION = 2000;  // Pump on for 2 seconds
const unsigned long STOP_DURATION = 2000;  // Car stops for 2 seconds

// ========== Simple HTML UI (Web Page) ==========
const char index_html[] PROGMEM = R"=====(<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8" />
  <title>ESP32 Web Car</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body {
      font-family: Arial, sans-serif;
      text-align: center;
      background: #111;
      color: #eee;
    }
    h1 {
      margin-top: 10px;
    }
    .btn {
      display: inline-block;
      padding: 18px 26px;
      margin: 8px;
      font-size: 18px;
      border-radius: 10px;
      border: none;
      cursor: pointer;
      min-width: 110px;
      background: #333;
      color: #fff;
    }
    .btn:active {
      transform: scale(0.97);
      background: #555;
    }
    .grid {
      margin-top: 25px;
    }
    .row {
      margin: 6px 0;
    }
    .mode-btn-on {
      background: #1b5e20;
    }
    .mode-btn-off {
      background: #b71c1c;
    }
    .fire-status {
      margin: 20px 0;
      padding: 15px;
      border-radius: 8px;
      font-size: 20px;
      font-weight: bold;
    }
    .fire-safe {
      background: #1b5e20;
      color: #fff;
    }
    .fire-detected {
      background: #b71c1c;
      color: #fff;
      animation: blink 0.5s infinite;
    }
    .sensor-panel {
      margin: 20px auto;
      padding: 15px;
      background: #222;
      border-radius: 8px;
      max-width: 300px;
    }
    .sensor-title {
      font-size: 18px;
      font-weight: bold;
      margin-bottom: 10px;
      color: #ff9800;
    }
    .sensor-value {
      font-size: 24px;
      font-weight: bold;
      margin: 5px 0;
    }
    .servo-panel {
      margin: 20px auto;
      padding: 15px;
      background: #1a237e;
      border-radius: 8px;
      max-width: 300px;
    }
    @keyframes blink {
      0%, 100% { opacity: 1; }
      50% { opacity: 0.5; }
    }
  </style>
</head>
<body>
  <h1>ESP32 Web Controlled Car</h1>
  <p>Hold the direction buttons to move. Toggle Obstacle Mode for auto driving.</p>

  <!-- NEW: Temperature and Humidity Panel -->
  <div class="sensor-panel">
    <div class="sensor-title">🌡️ ENVIRONMENT SENSOR</div>
    <div class="sensor-value" id="temperature">Temp: --°C</div>
    <div class="sensor-value" id="humidity">Humidity: --%</div>
  </div>

  <!-- NEW: Servo Status Panel -->
  <div class="servo-panel">
    <div class="sensor-title">🔄 FIRE SUPPRESSION SERVO</div>
    <div class="sensor-value" id="servoStatus">Status: Idle</div>
  </div>

  <div id="fireStatus" class="fire-status fire-safe">🔥 Fire Status: NO FIRE DETECTED</div>

  <div class="grid">
    <div class="row">
      <button class="btn" 
        onmousedown="sendCmd('f',1)" 
        onmouseup="sendCmd('f',0)"
        ontouchstart="sendCmd('f',1)" 
        ontouchend="sendCmd('f',0)">
        Forward
      </button>
    </div>
    <div class="row">
      <button class="btn"
        onmousedown="sendCmd('l',1)" 
        onmouseup="sendCmd('l',0)"
        ontouchstart="sendCmd('l',1)" 
        ontouchend="sendCmd('l',0)">
        Left
      </button>

      <button class="btn"
        onmousedown="sendCmd('s',1)" 
        onmouseup="sendCmd('s',0)"
        ontouchstart="sendCmd('s',1)" 
        ontouchend="sendCmd('s',0)">
        Stop
      </button>

      <button class="btn"
        onmousedown="sendCmd('r',1)" 
        onmouseup="sendCmd('r',0)"
        ontouchstart="sendCmd('r',1)" 
        ontouchend="sendCmd('r',0)">
        Right
      </button>
    </div>
    <div class="row">
      <button class="btn"
        onmousedown="sendCmd('b',1)" 
        onmouseup="sendCmd('b',0)"
        ontouchstart="sendCmd('b',1)" 
        ontouchend="sendCmd('b',0)">
        Backward
      </button>
    </div>
  </div>

  <h2>Obstacle Avoiding Mode</h2>
  <p>When ON, car moves forward and avoids obstacles automatically.</p>
  <div class="row">
    <button class="btn mode-btn-on" onclick="setMode(1)">Mode ON</button>
    <button class="btn mode-btn-off" onclick="setMode(0)">Mode OFF</button>
  </div>

  <script>
    function sendCmd(dir, state) {
      fetch(`/cmd?dir=${dir}&state=${state}`)
        .catch(e => console.log(e));
    }

    function setMode(auto) {
      fetch(`/mode?auto=${auto}`)
        .catch(e => console.log(e));
    }

    // Check fire status every 500ms
    function checkFireStatus() {
      fetch('/firestatus')
        .then(response => response.json())
        .then(data => {
          const fireDiv = document.getElementById('fireStatus');
          if (data.fire) {
            fireDiv.className = 'fire-status fire-detected';
            fireDiv.innerHTML = '🔥 Fire Status: FIRE DETECTED!';
          } else {
            fireDiv.className = 'fire-status fire-safe';
            fireDiv.innerHTML = '🔥 Fire Status: NO FIRE DETECTED';
          }
        })
        .catch(e => console.log(e));
    }

    // NEW: Get sensor data (temperature, humidity, servo status)
    function getSensorData() {
      fetch('/sensordata')
        .then(response => response.json())
        .then(data => {
          document.getElementById('temperature').innerHTML = `🌡️ Temperature: ${data.temp}°C`;
          document.getElementById('humidity').innerHTML = `💧 Humidity: ${data.humidity}%`;
          document.getElementById('servoStatus').innerHTML = `🔄 Servo: ${data.servoStatus}`;
        })
        .catch(e => console.log(e));
    }

    // Update fire status periodically
    setInterval(checkFireStatus, 500);
    
    // Update sensor data every 2 seconds
    setInterval(getSensorData, 2000);
  </script>
</body>
</html>)=====";

// ========== Motor Helper Functions with PWM ==========
void setMotorSpeed(uint8_t leftSpeed, uint8_t rightSpeed) {
  // leftSpeed -> ENA (CH_A), rightSpeed -> ENB (CH_B)
  ledcWrite(CH_A, leftSpeed);
  ledcWrite(CH_B, rightSpeed);
}

void driveStop() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  setMotorSpeed(0, 0);
}

void driveForward(uint8_t speed) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  setMotorSpeed(speed, speed);
}

void driveBackward(uint8_t speed) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  setMotorSpeed(speed, speed);
}

void driveLeft(uint8_t speed) {
  // left motor backward, right motor forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  // you can use different speeds for pivot if desired
  setMotorSpeed(speed, speed);
}

void driveRight(uint8_t speed) {
  // left motor forward, right motor backward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  setMotorSpeed(speed, speed);
}

// ========== Ultrasonic Distance Measurement ==========
float getDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);
  if (duration == 0) return -1.0;
  float distance = (duration * 0.0343) / 2.0;
  return distance;
}

// ========== NEW: DHT11 Functions ==========
void readDHTSensor() {
  unsigned long now = millis();
  if (now - lastDHTRead >= DHT_READ_INTERVAL) {
    float temp = dht.readTemperature();
    float hum = dht.readHumidity();
    
    if (!isnan(temp) && !isnan(hum)) {
      currentTemperature = temp;
      currentHumidity = hum;
      Serial.printf("Temperature: %.1f°C, Humidity: %.1f%%\n", currentTemperature, currentHumidity);
    } else {
      Serial.println("Failed to read from DHT sensor!");
    }
    lastDHTRead = now;
  }
}

// ========== NEW: Servo Control for Fire Response ==========
void updateServoForFire() {
  if (!fireDetected) {
    if (servoActive) {
      // Reset servo to initial position when no fire
      fireServo.write(30);
      servoActive = false;
      servoMovingForward = true;
    }
    return;
  }
  
  servoActive = true;
  unsigned long now = millis();
  
  if (now - lastServoMove >= SERVO_MOVE_DELAY) {
    if (servoMovingForward) {
      servoCurrentPos++;
      if (servoCurrentPos >= servoTargetPos) {
        servoCurrentPos = servoTargetPos;
        servoMovingForward = false;
      }
    } else {
      servoCurrentPos--;
      if (servoCurrentPos <= 30) {
        servoCurrentPos = 30;
        servoMovingForward = true;
      }
    }
    
    fireServo.write(servoCurrentPos);
    lastServoMove = now;
  }
}

// ========== Flame Detection ==========
bool detectFlame() {
  // Read all flame sensors (LOW means flame detected)
  int leftFlame = digitalRead(FLAME_LEFT_PIN);
  int middleFlame = digitalRead(FLAME_Middle_IR);
  int rightFlame = digitalRead(FLAME_RIGHT_PIN);
  
  // If any sensor detects flame (LOW signal), return true
  if (leftFlame == LOW || middleFlame == LOW || rightFlame == LOW) {
    return true;
  }
  return false;
}

// ========== Relay Control ==========
void pumpOn() {
  digitalWrite(RELAY_PIN, HIGH);
  pumpActive = true;
  Serial.println("PUMP ON - Fire detected!");
}

void pumpOff() {
  digitalWrite(RELAY_PIN, LOW);
  pumpActive = false;
  Serial.println("PUMP OFF");
}

// ========== Manual Movement Handler ==========
void handleManualMovement() {
  if (forwardCmd) {
    driveForward(manualSpeed);
  } else if (backCmd) {
    driveBackward(manualSpeed);
  } else if (leftCmd) {
    driveLeft(manualSpeed);
  } else if (rightCmd) {
    driveRight(manualSpeed);
  } else {
    driveStop();
  }
}

// ========== Auto Obstacle Avoiding State Machine ==========
void handleAutoObstacle() {
  unsigned long now = millis();

  // Check for fire first - if fire is detected, handle fire response
  if (fireDetected) {
    // Car is stopped and pump is active
    if (pumpActive && (now - pumpStartTime >= PUMP_DURATION)) {
      // 2 seconds passed, turn off pump and resume
      pumpOff();
      fireDetected = false;
      autoState = AUTO_FORWARD;
      Serial.println("Fire response complete - Resuming obstacle avoidance");
    }
    return; // Don't process normal auto mode while handling fire
  }

  // Check if flame is detected during auto mode
  if (detectFlame()) {
    // Stop the car and activate fire response
    driveStop();
    fireDetected = true;
    pumpStartTime = now;
    pumpOn();
    Serial.println("FIRE DETECTED! Stopping car and activating pump for 2 seconds");
    return;
  }

  switch (autoState) {
    case AUTO_IDLE:
      driveStop();
      autoState = AUTO_FORWARD;
      break;

    case AUTO_FORWARD: {
      float d = getDistanceCm();
      if (d > 0 && d < OBSTACLE_DIST_CM) {
        driveStop();
        autoState = AUTO_BACKWARD;
        autoStateStart = now;
      } else {
        driveForward(autoSpeed); // use autoSpeed (slower)
      }
      break;
    }

    case AUTO_BACKWARD:
      if (now - autoStateStart >= BACK_TIME) {
        driveStop();
        autoState = AUTO_TURN;
        autoStateStart = now;
      } else {
        driveBackward(autoSpeed);
      }
      break;

    case AUTO_TURN:
      if (turnLeftNext) {
        driveLeft(autoSpeed);
      } else {
        driveRight(autoSpeed);
      }
      if (now - autoStateStart >= TURN_TIME) {
        driveStop();
        turnLeftNext = !turnLeftNext;
        autoState = AUTO_FORWARD;
      }
      break;
  }
}

// ========== HTTP Handlers ==========

void handleRoot() {
  server.send_P(200, "text/html", index_html);
}

void handleCmd() {
  if (!server.hasArg("dir") || !server.hasArg("state")) {
    server.send(400, "text/plain", "Missing params");
    return;
  }

  String dir = server.arg("dir");
  int state  = server.arg("state").toInt();

  if (!obstacleMode) {
    bool pressed = (state != 0);
    if (dir == "f") {
      forwardCmd = pressed;
      if (pressed) { backCmd = leftCmd = rightCmd = false; }
    } else if (dir == "b") {
      backCmd = pressed;
      if (pressed) { forwardCmd = leftCmd = rightCmd = false; }
    } else if (dir == "l") {
      leftCmd = pressed;
      if (pressed) { forwardCmd = backCmd = rightCmd = false; }
    } else if (dir == "r") {
      rightCmd = pressed;
      if (pressed) { forwardCmd = backCmd = leftCmd = false; }
    } else if (dir == "s") {
      forwardCmd = backCmd = leftCmd = rightCmd = false;
      driveStop();
    }
  }

  server.send(200, "text/plain", "OK");
}

void handleMode() {
  if (!server.hasArg("auto")) {
    server.send(400, "text/plain", "Missing auto param");
    return;
  }

  int autoVal = server.arg("auto").toInt();
  if (autoVal == 1) {
    obstacleMode = true;
    forwardCmd = backCmd = leftCmd = rightCmd = false;
    autoState = AUTO_FORWARD;
    autoStateStart = millis();
  } else {
    obstacleMode = false;
    autoState = AUTO_IDLE;
    driveStop();
  }

  server.send(200, "text/plain", "Mode set");
}

void handleFireStatus() {
  String json = "{\"fire\":" + String(fireDetected ? "true" : "false") + "}";
  server.send(200, "application/json", json);
}

// NEW: Sensor data handler
void handleSensorData() {
  String servoStatus = servoActive ? "Moving (Fire Mode)" : "Idle";
  String json = "{\"temp\":" + String(currentTemperature, 1) + 
                ",\"humidity\":" + String(currentHumidity, 1) + 
                ",\"servoStatus\":\"" + servoStatus + "\"}";
  server.send(200, "application/json", json);
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

// ========== Setup & Loop ==========

void setup() {
  Serial.begin(115200);

  // Motor pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // PWM pins
  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);

  // setup ledc PWM channels
  ledcSetup(CH_A, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA_PIN, CH_A);
  ledcSetup(CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENB_PIN, CH_B);

  driveStop();

  // Ultrasonic pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Flame sensor pins
  pinMode(FLAME_LEFT_PIN, INPUT);
  pinMode(FLAME_Middle_IR, INPUT);
  pinMode(FLAME_RIGHT_PIN, INPUT);

  // Relay pin
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);  // Start with pump off

  // NEW: Initialize DHT11 sensor
  dht.begin();
  Serial.println("DHT11 sensor initialized");

  // NEW: Initialize Servo
  fireServo.attach(SERVO_PIN);
  fireServo.write(30);  // Start at 30 degrees
  Serial.println("Servo initialized at 30 degrees");

  // WiFi AP mode
  WiFi.mode(WIFI_AP);
  WiFi.softAP(apSsid, apPassword);

  Serial.println();
  Serial.println("AP started");
  Serial.print("SSID: ");
  Serial.println(apSsid);
  Serial.print("IP address: ");
  Serial.println(WiFi.softAPIP());

  // Web server routes
  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/mode", handleMode);
  server.on("/firestatus", handleFireStatus);
  server.on("/sensordata", handleSensorData);  // NEW route
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("HTTP server started");
}

void loop() {
  server.handleClient();
  
  // NEW: Read DHT11 sensor periodically
  readDHTSensor();
  
  // NEW: Update servo movement when fire detected
  updateServoForFire();

  if (obstacleMode) {
    handleAutoObstacle();
  } else {
    handleManualMovement();
  }

  delay(5);
}
