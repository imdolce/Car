#include <ESP8266WiFi.h>
#include <espnow.h>
#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>

// --- Pin Definitions ---
// Motor Control (L298N)
const int ENA = D6; // Enable pin, controls speed (PWM)
const int IN1 = D7; // Input 1 for Motor Driver
const int IN2 = D8; // Input 2 for Motor Driver
// Servo Control
const int SERVO_PIN = D5;
// WLED (NeoPixel)
const int NEOPIXEL_PIN = D3;

// --- Hardware & State Objects ---
Servo steeringServo;
Adafruit_NeoPixel pixel(1, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

// --- Communication Data Structure (Efficient Format) ---
struct ControlData {
  uint8_t throttle; // 0-100, 50 is center
  uint8_t steering; // 0-100, 50 is center
  uint8_t flags;    // Bit-packed flags for commands
};
ControlData packet;
const uint8_t FLAG_START_AUTO_MODE = 1 << 0; // Command to start automatic mode
const uint8_t FLAG_CANCEL_AUTO_MODE = 1 << 1; // Command to cancel automatic mode

// --- Global State Variables ---
volatile uint8_t throttle_val = 50;
volatile uint8_t steering_val = 50;
volatile uint8_t command_flags = 0;

unsigned long lastPacketTime = 0;
const unsigned long CONNECTION_TIMEOUT = 1000; // 1 second

enum OpMode { MANUAL, AUTOMATIC };
OpMode currentMode = MANUAL;

enum ConnStatus { DISCONNECTED, CONNECTED };
ConnStatus connectionStatus = DISCONNECTED;

// --- Automatic Mode Control ---
unsigned long autoModeStartTime = 0;
const int AUTO_MODE_SPEED = 700; // A fixed speed for auto mode
const unsigned long AUTO_FORWARD_DURATION = 2000; // ms
const unsigned long AUTO_REVERSE_DURATION = 2000; // ms

// --- Forward Declarations ---
void moveForward(int speed);
void moveReverse(int speed);
void stopMotor();
void handleSteering(int steeringValue);
void updateLedStatus();
void runAutomaticMode();

// --- ESP-NOW Callback ---
void onDataReceived(uint8_t *mac, uint8_t *data, uint8_t len) {
  if (len == sizeof(ControlData)) {
    memcpy(&packet, data, sizeof(packet));
    throttle_val = packet.throttle;
    steering_val = packet.steering;
    command_flags = packet.flags;
    
    lastPacketTime = millis();
    if (connectionStatus == DISCONNECTED) {
      connectionStatus = CONNECTED;
      Serial.println("Connected to transmitter.");
    }
  }
}

void setup() {
  Serial.begin(115200);

  // --- Hardware Initialization ---
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  stopMotor();

  steeringServo.attach(SERVO_PIN, 500, 2500);
  handleSteering(50); // Center servo on startup

  pixel.begin();
  pixel.setBrightness(50);
  updateLedStatus();

  // --- WiFi & ESP-NOW Setup ---
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != 0) {
    Serial.println("ESP-NOW init failed");
    ESP.restart();
  }

  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
  esp_now_register_recv_cb(onDataReceived);
}

void loop() {
  // --- Check Connection Status ---
  if (millis() - lastPacketTime > CONNECTION_TIMEOUT) {
    if (connectionStatus == CONNECTED) {
      Serial.println("Connection lost. Stopping.");
      connectionStatus = DISCONNECTED;
      currentMode = MANUAL; // Revert to manual on disconnect
      stopMotor();
      handleSteering(50); // Center steering
    }
  }

  // --- Process Commands ---
  if (command_flags & FLAG_CANCEL_AUTO_MODE) {
    if (currentMode == AUTOMATIC) {
      Serial.println("Returning to Manual Mode.");
      currentMode = MANUAL;
      stopMotor(); // Stop before returning control
    }
  } else if (command_flags & FLAG_START_AUTO_MODE) {
    if (currentMode == MANUAL) {
      Serial.println("Switching to Automatic Mode.");
      currentMode = AUTOMATIC;
      autoModeStartTime = millis(); // Reset timer for auto sequence
    }
  }
  command_flags = 0; // Clear flags after processing

  // --- Main Logic Switch ---
  switch (currentMode) {
    case MANUAL:
    {
      handleSteering(steering_val);
      // Throttle control with dead zone
      const int deadZone_low = 45;
      const int deadZone_high = 55;
      const int max_pwm = 1023;
      
      if (throttle_val > deadZone_high) {
        int speed = map(throttle_val, deadZone_high + 1, 100, 0, max_pwm);
        moveForward(speed);
      } else if (throttle_val < deadZone_low) {
        int speed = map(throttle_val, deadZone_low - 1, 0, 0, max_pwm);
        moveReverse(speed);
      } else {
        stopMotor();
      }
      break;
    }

    case AUTOMATIC:
      runAutomaticMode();
      break;
      
    default:
      // Safety default: stop all movement
      stopMotor();
      handleSteering(50);
      break;
  }

  // --- Update Status LED ---
  updateLedStatus();
  delay(10);
}

// --- Control Functions ---

void runAutomaticMode() {
  unsigned long elapsed = millis() - autoModeStartTime;
  unsigned long cycleTime = AUTO_FORWARD_DURATION + AUTO_REVERSE_DURATION;

  if (elapsed % cycleTime < AUTO_FORWARD_DURATION) {
    moveForward(AUTO_MODE_SPEED);
  } else {
    moveReverse(AUTO_MODE_SPEED);
  }
}

void handleSteering(int steeringValue) {
  // Map steering value (0-100) to servo angle (e.g., 30-150 degrees)
  // Adjust these values to get the desired steering range
  int servoAngle = map(steeringValue, 0, 100, 30, 150);
  steeringServo.write(servoAngle);
}

void updateLedStatus() {
  static unsigned long lastBlinkTime = 0;
  static bool ledState = false;
  unsigned long now = millis();

  if (connectionStatus == DISCONNECTED) {
    // Blinking blue for searching
    if (now - lastBlinkTime > 500) {
      lastBlinkTime = now;
      ledState = !ledState;
      pixel.setPixelColor(0, ledState ? pixel.Color(0, 0, 255) : pixel.Color(0, 0, 0));
      pixel.show();
    }
  } else { // CONNECTED
    switch (currentMode) {
      case MANUAL:
        pixel.setPixelColor(0, pixel.Color(0, 255, 255)); // Turquoise
        break;
      case AUTOMATIC:
        pixel.setPixelColor(0, pixel.Color(255, 0, 0)); // Red
        break;
    }
    pixel.show();
  }
}

// --- Motor Primitives ---
void moveForward(int speed) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, constrain(speed, 0, 1023));
}

void moveReverse(int speed) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, constrain(speed, 0, 1023));
}

void stopMotor() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
}