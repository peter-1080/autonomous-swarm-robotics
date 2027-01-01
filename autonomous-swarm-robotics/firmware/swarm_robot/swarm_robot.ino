#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <MPU6050.h>
#include <Adafruit_NeoPixel.h>

//ROBOT_ID  1,2,3..
#define ROBOT_ID 1

const char* WIFI_SSID = "USER";
const char* WIFI_PASSWORD = "12345678";
const uint16_t UDP_PORT = 5005;


#define RGB_PIN 48
#define STBY 9
#define AIN1 12
#define AIN2 13
#define BIN1 10
#define BIN2 11
#define PWMA 14
#define PWMB 15
#define ENC_L 4
#define ENC_R 5
#define MPU_SDA 8
#define MPU_SCL 7

#define PWM_FREQ 1000
#define PWM_RES 8
#define PWM_MAX 180
#define MIN_PWM 55

// Replace these with measured/calibrated values.
const float MAX_CMD_MM_S = 180.0f;
const float WHEEL_BASE_MM = 140.0f;

WiFiUDP udp;
MPU6050 mpu;
Adafruit_NeoPixel rgb(1, RGB_PIN, NEO_GRB + NEO_KHZ800);

volatile uint32_t leftTicks = 0;
volatile uint32_t rightTicks = 0;
float targetLinear = 0.0f;
float targetAngular = 0.0f;
float headingDeg = 0.0f;
float gyroBiasZ = 0.0f;

uint32_t lastCommandMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastStatusMs = 0;

void IRAM_ATTR leftEncoderISR() { leftTicks++; }
void IRAM_ATTR rightEncoderISR() { rightTicks++; }

void statusColor(uint8_t r, uint8_t g, uint8_t b) {
  rgb.setPixelColor(0, rgb.Color(r, g, b));
  rgb.show();
}

void oneMotor(int pwmPin, int in1, int in2, int value) {
  value = constrain(value, -PWM_MAX, PWM_MAX);
  if (value == 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    ledcWrite(pwmPin, 0);
    return;
  }
  digitalWrite(in1, value > 0 ? HIGH : LOW);
  digitalWrite(in2, value > 0 ? LOW : HIGH);
  int duty = abs(value);
  if (duty < MIN_PWM) duty = MIN_PWM;
  ledcWrite(pwmPin, duty); // Arduino-ESP32 3.x: ledcWrite uses the pin.
}

void setMotors(int left, int right) {
  oneMotor(PWMA, AIN1, AIN2, left);
  oneMotor(PWMB, BIN1, BIN2, right);
}

void stopMotors() { setMotors(0, 0); }

void calibrateGyro() {
  const int samples = 800;
  int64_t sum = 0;
  int16_t gx, gy, gz;
  stopMotors();
  delay(500);
  for (int i = 0; i < samples; i++) {
    mpu.getRotation(&gx, &gy, &gz);
    sum += gz;
    delay(3);
  }
  gyroBiasZ = (float)sum / samples;
}

void updateHeading(float dt) {
  int16_t gx, gy, gz;
  mpu.getRotation(&gx, &gy, &gz);
  float rateDps = ((float)gz - gyroBiasZ) / 131.0f;
  headingDeg += rateDps * dt;
  if (headingDeg > 180.0f) headingDeg -= 360.0f;
  if (headingDeg < -180.0f) headingDeg += 360.0f;
}

void handleCommand(const char* packet) {
  // Format: CMD,<robot_id>,<linear_mm_s>,<angular_deg_s>
  int id;
  float v, w;
  if (sscanf(packet, "CMD,%d,%f,%f", &id, &v, &w) == 3 && id == ROBOT_ID) {
    targetLinear = constrain(v, -MAX_CMD_MM_S, MAX_CMD_MM_S);
    targetAngular = constrain(w, -120.0f, 120.0f);
    lastCommandMs = millis();
    statusColor(0, 0, 255);
  }
}

void sendStatus() {
  uint32_t l, r;
  noInterrupts();
  l = leftTicks;
  r = rightTicks;
  interrupts();

  char msg[100];
  snprintf(msg, sizeof(msg), "STATUS,%d,%lu,%lu,%.2f",
           ROBOT_ID, (unsigned long)l, (unsigned long)r, headingDeg);
  udp.beginPacket(udp.remoteIP(), udp.remotePort());
  udp.write((const uint8_t*)msg, strlen(msg));
  udp.endPacket();
}

void setup() {
  Serial.begin(115200);
  rgb.begin();
  rgb.setBrightness(35);
  statusColor(255, 0, 0);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  ledcAttach(PWMA, PWM_FREQ, PWM_RES);
  ledcAttach(PWMB, PWM_FREQ, PWM_RES);

  pinMode(ENC_L, INPUT_PULLUP);
  pinMode(ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), rightEncoderISR, RISING);

  Wire.begin(MPU_SDA, MPU_SCL);
  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("ERROR: MPU6050 not detected");
    statusColor(255, 0, 0);
    while (true) delay(1000);
  }
  calibrateGyro();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) delay(300);
  udp.begin(UDP_PORT);

  lastCommandMs = millis();
  lastControlMs = millis();
  Serial.print("Robot ");
  Serial.print(ROBOT_ID);
  Serial.print(" IP: ");
  Serial.println(WiFi.localIP());
  statusColor(0, 255, 0);
}

void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    char packet[96];
    int n = udp.read(packet, sizeof(packet) - 1);
    if (n > 0) {
      packet[n] = '\\0';
      handleCommand(packet);
    }
  }

  uint32_t now = millis();
  if (now - lastCommandMs > 400) {
    targetLinear = 0.0f;
    targetAngular = 0.0f;
    statusColor(0, 255, 0);
  }

  // Fixed-rate low-level loop.
  if (now - lastControlMs >= 20) {
    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;
    updateHeading(dt);

    float halfTrack = WHEEL_BASE_MM * 0.5f;
    float wRad = targetAngular * 0.01745329252f;
    float leftMmS = targetLinear - wRad * halfTrack;
    float rightMmS = targetLinear + wRad * halfTrack;

    // Initial calibrated-later PWM mapping; not closed-loop speed PID.
    int leftPwm = (int)(leftMmS / MAX_CMD_MM_S * PWM_MAX);
    int rightPwm = (int)(rightMmS / MAX_CMD_MM_S * PWM_MAX);

    float correction = constrain(headingDeg * 0.8f, -35.0f, 35.0f);
    if (fabs(targetLinear) > 1.0f) {
      leftPwm -= (int)correction;
      rightPwm += (int)correction;
    }
    setMotors(constrain(leftPwm, -PWM_MAX, PWM_MAX),
              constrain(rightPwm, -PWM_MAX, PWM_MAX));
  }

  if (now - lastStatusMs >= 100) {
    lastStatusMs = now;
    if (udp.remotePort() != 0) sendStatus();
  }
}
