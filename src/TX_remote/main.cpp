#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP8266WiFi.h>
#include <espnow.h>

// --- AXIS CONFIGURATION ---
const bool INVERT_THROTTLE = false; // Set to true to invert throttle (Y-axis)
const bool INVERT_STEERING = false; // Set to true to invert steering (X-axis)

// --- OLED Display Setup ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// --- ADC Setup ---
Adafruit_ADS1115 ads;

// --- Button Pin Definitions ---
const int START_AUTO_BUTTON_PIN = D5;
const int CANCEL_AUTO_BUTTON_PIN = D6;

// --- Interrupt Handling ---
volatile bool startAutoFlag = false;
volatile bool cancelAutoFlag = false;
volatile unsigned long lastInterruptTime = 0;
const unsigned long DEBOUNCE_DELAY = 200; // ms

// --- ESP-NOW & Communication ---
// IMPORTANT: Replace with the MAC address of your receiver
uint8_t receiverMac[] = {0x24, 0xD7, 0xEB, 0xEB, 0xFB, 0x2D};

struct ControlData {
  int8_t throttle; // -100 to 100
  int8_t steering; // -100 to 100
  uint8_t flags;    // Bit-packed flags for commands
};
ControlData dataToSend;
const uint8_t FLAG_START_AUTO_MODE = 1 << 0;
const uint8_t FLAG_CANCEL_AUTO_MODE = 1 << 1;

unsigned long lastSendTime = 0;
const int SEND_INTERVAL = 50; // ms

// --- Joystick Calibration & Visualization ---
const float VREF = 5.0;
const float X_CENTER = 2.58;
const float Y_CENTER = 2.50;
const int JOY_CENTER_X = 32;
const int JOY_CENTER_Y = 32;
const int JOY_RADIUS = 26;

// --- Forward Declarations ---
void showSplashScreen();

// --- Interrupt Service Routines ---
void IRAM_ATTR handleStartAuto() {
  if (millis() - lastInterruptTime > DEBOUNCE_DELAY) {
    startAutoFlag = true;
    lastInterruptTime = millis();
  }
}

void IRAM_ATTR handleCancelAuto() {
  if (millis() - lastInterruptTime > DEBOUNCE_DELAY) {
    cancelAutoFlag = true;
    lastInterruptTime = millis();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("\n--- Transmitter Booting Up ---");

  // --- Hardware Init ---
  pinMode(START_AUTO_BUTTON_PIN, INPUT_PULLUP);
  pinMode(CANCEL_AUTO_BUTTON_PIN, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(START_AUTO_BUTTON_PIN), handleStartAuto, FALLING);
  attachInterrupt(digitalPinToInterrupt(CANCEL_AUTO_BUTTON_PIN), handleCancelAuto, FALLING);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    for (;;);
  }
  showSplashScreen();

  if (!ads.begin()) {
    Serial.println("Failed to initialize ADS1115!");
    while (1);
  }
  ads.setGain(GAIN_TWOTHIRDS);

  // --- WiFi & ESP-NOW Init ---
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != 0) {
    Serial.println("ESP-NOW Init Failed");
    ESP.restart();
  }

  esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER);
  esp_now_add_peer(receiverMac, ESP_NOW_ROLE_SLAVE, 1, NULL, 0);
}

void loop() {
  // --- Read & Process Inputs ---
  int16_t xRaw = ads.readADC_SingleEnded(0);
  int16_t yRaw = ads.readADC_SingleEnded(1);
  float xVolt = xRaw * 0.1875 / 1000.0;
  float yVolt = yRaw * 0.1875 / 1000.0;
  float xNorm = (xVolt - X_CENTER) / (VREF / 2.0);
  float yNorm = (yVolt - Y_CENTER) / (VREF / 2.0);

  // --- Prepare Data Packet With Axis Inversion ---
  float yMultiplier = INVERT_THROTTLE ? 1.0 : -1.0;
  float xMultiplier = INVERT_STEERING ? -1.0 : 1.0;

  dataToSend.throttle = constrain(yNorm * yMultiplier * 100.0, -100, 100);
  dataToSend.steering = constrain(xNorm * xMultiplier * 100.0, -100, 100);

  dataToSend.flags = 0;
  if (startAutoFlag) {
    dataToSend.flags |= FLAG_START_AUTO_MODE;
    startAutoFlag = false; // Clear flag
  }
  if (cancelAutoFlag) {
    dataToSend.flags |= FLAG_CANCEL_AUTO_MODE;
    cancelAutoFlag = false; // Clear flag
  }

  // --- Send Data Periodically ---
  if (millis() - lastSendTime > SEND_INTERVAL) {
    // Create a critical section to prevent ISR corruption of esp_now_send
    noInterrupts();
    esp_now_send(receiverMac, (uint8_t *) &dataToSend, sizeof(dataToSend));
    interrupts();

    lastSendTime = millis();
    Serial.printf("Sending: Throttle=%-3d | Steering=%-3d | Flags=%d\n",
                  dataToSend.throttle, dataToSend.steering, dataToSend.flags);
  }

  // --- Update Display ---
  display.clearDisplay();

  // --- Draw Joystick Visualizer (reflects physical stick position) ---
  int xPos = JOY_CENTER_X + (int)(xNorm * JOY_RADIUS);
  int yPos = JOY_CENTER_Y + (int)(yNorm * JOY_RADIUS);

  float dx = xPos - JOY_CENTER_X;
  float dy = yPos - JOY_CENTER_Y;
  float dist = sqrt(dx * dx + dy * dy);
  if (dist > JOY_RADIUS) {
    xPos = JOY_CENTER_X + (int)(dx * JOY_RADIUS / dist);
    yPos = JOY_CENTER_Y + (int)(dy * JOY_RADIUS / dist);
  }
  display.drawCircle(JOY_CENTER_X, JOY_CENTER_Y, JOY_RADIUS, SSD1306_WHITE);
  display.fillCircle(xPos, yPos, 3, SSD1306_WHITE);
  display.drawFastVLine(63, 0, 64, SSD1306_WHITE); // Separator line

  // --- Draw Text Data ---
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(68, 5);
  display.print("Thr: ");
  display.print(dataToSend.throttle);
  display.setCursor(68, 25);
  display.print("Ste: ");
  display.print(dataToSend.steering);

  display.setCursor(68, 48);
  if(dataToSend.flags & FLAG_START_AUTO_MODE) display.print("AUTO");
  if(dataToSend.flags & FLAG_CANCEL_AUTO_MODE) display.print("CANCEL");
  
  display.display();
}

void showSplashScreen() {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(4, 10);
  display.println("ESP RC Car");
  display.setTextSize(1);
  display.setCursor(14, 35);
  display.println("TX Firmware v1.0");
  display.drawRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, SSD1306_WHITE);
  display.display();
  delay(2000);
}