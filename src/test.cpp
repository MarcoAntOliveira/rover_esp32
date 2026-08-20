#include <Arduino.h>
#include <MX1508.h>

// ==========================================
// DEFINIÇÃO DOS PINOS (ESP32)
// ==========================================
#define M1_IN1 13
#define M1_IN2 12
#define M2_IN3 27
#define M2_IN4 26

// Usa PWM_2PIN em vez de um numero inteiro para casar com o enum da biblioteca
MX1508 motorA(M1_IN1, M1_IN2, FAST_DECAY, PWM_2PIN);
MX1508 motorB(M2_IN3, M2_IN4, FAST_DECAY, PWM_2PIN);

// Declaracao da resolucao no ESP32 (0 a 255 por padrao no analogWrite)
int resolution = 255; 

void setup() {
  Serial.begin(115200);
}

void loop() {
  static unsigned long lastMilli = 0;
  static bool cwDirection = true; 
  static int pwm = 1;
  
  if (millis() - lastMilli > 50) { // a cada 50 ms
    if (cwDirection && pwm++ > resolution / 2) {  
      cwDirection = false;
    } else if (!cwDirection && pwm-- < -(resolution / 2)) {
      cwDirection = true;
    } 

    motorA.motorGo(pwm);
    motorB.motorGo(pwm);

    lastMilli = millis();
    Serial.println(motorA.getPWM());
  }
}