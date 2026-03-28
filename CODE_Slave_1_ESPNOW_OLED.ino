#include <ESP32Servo.h>
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ====================== OLED ======================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ====================== PINS ======================
#define enA 13
#define in1 12
#define in2 14
#define in3 27
#define in4 26
#define enB 25

#define CAPTEUR_GAUCHE  32
#define CAPTEUR_CENTRE  34
#define CAPTEUR_DROIT   33

#define trigger 5
#define echo 4

#define servoPin 18

// ====================== ESP-NOW ======================
typedef struct struct_message {
  int distance;
  int pluie;
} struct_message;

struct_message receivedData;

// ===== CALLBACK =====
void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  memcpy(&receivedData, incomingData, sizeof(receivedData));

  Serial.println("===== DATA RECEIVED =====");
  Serial.print("Distance: "); Serial.print(receivedData.distance); Serial.println(" cm");
  Serial.print("Pluie: "); Serial.println(receivedData.pluie);
  Serial.println("=========================");

  // ===== AFFICHAGE OLED =====
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);
  display.print("Distance: "); display.print(receivedData.distance); display.println(" cm");

  display.setCursor(0,20);
  if(receivedData.pluie > 2500) display.println("Pluie: pas de pluie");
  else display.println("Pluie: pluie tombee");

  display.display();
}

// ====================== PARAMETRES ======================
const int SEUIL = 150;
#define BASE_SPEED 100
#define MAX_SPEED  200
#define CORR_SPEED 40
const int Set = 15;
int lastDir = 0;

Servo myServo;
int distance_L = 0;
int distance_F = 0;
int distance_R = 0;

// ====================== SETUP ======================
void setup() {
  Serial.begin(115200);

  // ===== ROBOT =====
  pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);
  pinMode(enA, OUTPUT); pinMode(enB, OUTPUT);

  pinMode(CAPTEUR_GAUCHE, INPUT);
  pinMode(CAPTEUR_CENTRE, INPUT);
  pinMode(CAPTEUR_DROIT, INPUT);

  pinMode(trigger, OUTPUT);
  pinMode(echo, INPUT);
  digitalWrite(trigger, LOW);

  myServo.attach(servoPin);
  myServo.write(90);
  delay(200);

  // ===== OLED =====
  if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 allocation failed");
    for(;;);
  }
  display.clearDisplay();

  // ===== ESP-NOW =====
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("Erreur ESP-NOW");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  Serial.println("Robot + ESP-NOW prêt");
}

// ====================== LOOP ======================
void loop() {
  // ===== ROBOT NORMAL =====
  distance_F = Ultrasonic_read();

  if (distance_F > 2 && distance_F < Set) {
    Check_side();
  } else {
    followLine();
  }

  delay(10);
}

// ====================== SUIVI DE LIGNE ======================
void followLine() {
  int G = analogRead(CAPTEUR_GAUCHE) > SEUIL ? 1 : 0;
  int D = analogRead(CAPTEUR_DROIT)  > SEUIL ? 1 : 0;
  int C = analogRead(CAPTEUR_CENTRE) > SEUIL ? 1 : 0;

  int leftSpeed  = BASE_SPEED;
  int rightSpeed = BASE_SPEED;

  if (C == 1 && G == 0 && D == 0) {
    leftSpeed = BASE_SPEED; rightSpeed = BASE_SPEED;
  }
  else if (G == 1 && C == 0) {
    lastDir = -1; leftSpeed = CORR_SPEED; rightSpeed = MAX_SPEED;
  }
  else if (D == 1 && C == 0) {
    lastDir = 1; leftSpeed = MAX_SPEED; rightSpeed = CORR_SPEED;
  }
  else if (C == 1 && G == 1) {
    leftSpeed = CORR_SPEED; rightSpeed = BASE_SPEED;
  }
  else if (C == 1 && D == 1) {
    leftSpeed = BASE_SPEED; rightSpeed = CORR_SPEED;
  }
  else {
    if (lastDir == -1) { leftSpeed = CORR_SPEED; rightSpeed = MAX_SPEED; }
    else { leftSpeed = MAX_SPEED; rightSpeed = CORR_SPEED; }
  }

  drive(leftSpeed, rightSpeed);
}

// ====================== DRIVE ======================
void drive(int speedLeft, int speedRight) {
  digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW); digitalWrite(in4, HIGH);
  analogWrite(enA, speedLeft);
  analogWrite(enB, speedRight);
}

// ====================== EVITEMENT ======================
void Check_side() {
  Stop();
  delay(200);

  myServo.write(30);
  delay(700);
  distance_R = Ultrasonic_read();

  myServo.write(130);
  delay(700);
  distance_L = Ultrasonic_read();

  myServo.write(90);
  delay(300);

  compareDistance();
}

void compareDistance() {
  if (distance_L > distance_R && distance_L > Set + 5) {
    turnLeftObstacle();
    delay(500);
    drive(BASE_SPEED, BASE_SPEED);
    delay(600);
    turnRightObstacle();
    delay(1000);
  }
  else if (distance_R > Set + 5) {
    turnRightObstacle();
    delay(500);
    drive(BASE_SPEED, BASE_SPEED);
    delay(600);
    turnLeftObstacle();
    delay(1000);
  }
  else {
    backword();
    delay(500);
    Stop();
    delay(200);
    turnRightObstacle();
    delay(600);
  }
}

// ====================== ULTRASON ======================
int Ultrasonic_read() {
  digitalWrite(trigger, LOW);
  delayMicroseconds(2);
  digitalWrite(trigger, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger, LOW);

  long duration = pulseIn(echo, HIGH, 30000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

// ====================== MOUVEMENTS ======================
void backword() {
  digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH); digitalWrite(in4, LOW);
  analogWrite(enA, BASE_SPEED);
  analogWrite(enB, BASE_SPEED);
}

void Stop() {
  digitalWrite(in1, LOW); digitalWrite(in2, LOW);
  digitalWrite(in3, LOW); digitalWrite(in4, LOW);
  analogWrite(enA, 0); analogWrite(enB, 0);
}

void turnRightObstacle() {
  digitalWrite(in1, LOW); digitalWrite(in2, LOW);
  digitalWrite(in3, LOW); digitalWrite(in4, HIGH);
  analogWrite(enA, 0); analogWrite(enB, MAX_SPEED);
}

void turnLeftObstacle() {
  digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW); digitalWrite(in4, LOW);
  analogWrite(enA, MAX_SPEED); analogWrite(enB, 0);
}