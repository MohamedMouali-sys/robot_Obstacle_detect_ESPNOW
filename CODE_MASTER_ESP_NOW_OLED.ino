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
// ====================== MOTEURS ======================
#define IN1  13
#define IN2  14
#define IN3  27
#define IN4  26
#define ENA  25
#define ENB  12

// ====================== CAPTEURS ======================
#define CAPTEUR_GAUCHE 33
#define CAPTEUR_DROIT  35
#define CAPTEUR_CENTRE 15

// ====================== ULTRASON ======================
#define TRIG_PIN 5
#define ECHO_PIN 4
#define DISTANCE_EVITEMENT 20

// ====================== SERVO ======================
#define SERVO_PIN 2
Servo myServo;

#define PIN_PLUIE 34   // Pin analogique
#define SEUIL_PLUIE 2500 // seuil pluie
#define SEUIL_IR 150

unsigned long previousMillis = 0;
const unsigned long interval = 1000; // 1 seconde

// ====================== ESP-NOW ======================
uint8_t broadcastAddress1[] = {0x6c,0xc8,0x40,0x05,0xf3,0x88};
uint8_t broadcastAddress2[] = {0x24,0x6F,0x28,0xDD,0xEE,0xFF};

typedef struct struct_message {
  int distance;
  int pluie;
} struct_message;

struct_message dataToSend;
esp_now_peer_info_t peerInfo;

// ====================== PARAMETRES ======================
#define BASE_SPEED 70
#define CORR_SPEED 30
#define MAX_SPEED  130

int lastDir = 0;

// ====================== CALLBACK ======================
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
 // Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Send OK" : "Send Fail");
}

// ====================== SETUP ======================
void setup() {
  Serial.begin(115200);

  // Moteurs
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);

  // Capteurs
  pinMode(CAPTEUR_GAUCHE, INPUT);
  pinMode(CAPTEUR_DROIT, INPUT);
  pinMode(CAPTEUR_CENTRE, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Servo
  myServo.attach(SERVO_PIN);
  myServo.write(90);

  // OLED
  if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 allocation failed");
    for(;;);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // ESP-NOW
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Error");
    return;
  }
  esp_now_register_send_cb(OnDataSent);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  memcpy(peerInfo.peer_addr, broadcastAddress1, 6);
  esp_now_add_peer(&peerInfo);
  memcpy(peerInfo.peer_addr, broadcastAddress2, 6);
  esp_now_add_peer(&peerInfo);
}

// ====================== LOOP ======================
void loop() {
  int distance = getDistance();
  int pluie = analogRead(PIN_PLUIE);

  // Affichage OLED
  display.clearDisplay();
  display.setCursor(0,0);
  display.print("Distance: "); display.print(distance); display.println(" cm");

  display.setCursor(0,20);
  if(pluie > SEUIL_PLUIE) display.println("Pluie: pas de pluie");
  else display.println("Pluie: pluie tombee");
  display.display();

  // Robot
  if (distance < DISTANCE_EVITEMENT) avoidObstacle();
  else followLine();

  // ESP-NOW
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;
    dataToSend.distance = distance;
    dataToSend.pluie = pluie;
    esp_now_send(0, (uint8_t *) &dataToSend, sizeof(dataToSend));
  }
}

// ====================== DISTANCE ======================
int getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if(duration == 0) return 400;
  return duration * 0.034 / 2;
}

// ====================== EVITEMENT ======================
void avoidObstacle() {
   drive(0, 0); delay(500);
  drive(0, MAX_SPEED); delay(500);
  drive(MAX_SPEED, MAX_SPEED); delay(600);
  drive(MAX_SPEED, 0); delay(1000);
}

// ====================== SUIVI LIGNE ======================
void followLine() {
  int G = analogRead(CAPTEUR_GAUCHE) > SEUIL_IR ? 1 : 0;
  int D = analogRead(CAPTEUR_DROIT)  > SEUIL_IR ? 1 : 0;
  int C = analogRead(CAPTEUR_CENTRE) > SEUIL_IR ? 1 : 0;

  int leftSpeed  = BASE_SPEED;
  int rightSpeed = BASE_SPEED;

  if (C == 1 && G == 0 && D == 0) leftSpeed = rightSpeed = BASE_SPEED;
  else if (G == 1 && C == 0) { lastDir=-1; leftSpeed=CORR_SPEED; rightSpeed=MAX_SPEED; }
  else if (D == 1 && C == 0) { lastDir=1; leftSpeed=MAX_SPEED; rightSpeed=CORR_SPEED; }
  else if (C==1 && G==1) { leftSpeed=CORR_SPEED; rightSpeed=BASE_SPEED; }
  else if (C==1 && D==1) { leftSpeed=BASE_SPEED; rightSpeed=CORR_SPEED; }
  else { if(lastDir==-1){leftSpeed=CORR_SPEED; rightSpeed=MAX_SPEED;} else {leftSpeed=MAX_SPEED; rightSpeed=CORR_SPEED;} }

  drive(leftSpeed, rightSpeed);
}

// ====================== MOTEURS ======================
void drive(int speedLeft, int speedRight) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);

  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
}