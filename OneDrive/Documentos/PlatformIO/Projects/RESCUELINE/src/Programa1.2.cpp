#include <Arduino.h>
/*
  Código unificado:
  - Seguidor de línea 5 sensores con PID (suave) -> controla 2 lados (izq/der) con PWM ledc del ESP32
  - Sensor de color GY-31 (TCS3200) mirando al frente -> activa buzzer cuando detecta NEGRO o PLATEADO
  - El robot NO cambia su comportamiento motriz cuando suena el buzzer (solo beep corto).
  - Comentarios indican cambios/elecciones de pines y notas de calibración.

  NOTAS IMPORTANTES sobre pines:
  - He reconciliado y cambiado pines para evitar conflictos entre ADC de sensores y control de motores.
  - Asegúrate de revisar el wiring físico y cambiar los defines si tu hardware difiere.
*/
// ===================== MOTOR / LINE FOLLOWER PINS =====================
// He escogido pines que evitan conflicto con ADC1 (32..39) usados por los sensores.
// También elegí PWM pins compatibles con ledc en ESP32.
// ----- Elección final de pines (revisar si quieres otros) -----
// PWM (EN) pins
#define LEFT_PWM_PIN  12   // ENB del driver izquierdo  <-- elegido para coincidir con comentario inicial
#define RIGHT_PWM_PIN 25   // ENA del driver derecho   <-- elegido para coincidir con comentario inicial
// Direcciones (2 pines por lado -> dirección H/L)
#define LEFT_DIR_A  13     // IN1 izquierda
#define LEFT_DIR_B  14     // IN2 izquierda

#define RIGHT_DIR_A 26     // IN1 derecha
#define RIGHT_DIR_B 27     // IN2 derecha

// Comentario de cambios:
// - Consolidé a 2 pines de dirección por lado (en vez de 4) para simplificar.
// - LEFT_PWM_PIN = 25 y RIGHT_PWM_PIN = 14 elegidos según tu comentario inicial.
// - LEFT_DIR_A/B y RIGHT_DIR_A/B evitamos usar 32..39 (reservados para ADC).

// ===================== SENSORES DE LÍNEA (ADC) =====================
// Usamos ADC1 (pines 32..36) que son seguros para analogRead() en ESP32.
const int S1 = 32; // extremo izquierdo  (ADC1_CH4)
const int S2 = 33; // izquierdo          (ADC1_CH5)
const int S3 = 34; // centro             (ADC1_CH6)
const int S4 = 35; // derecho            (ADC1_CH7)
const int S5 = 36; // extremo derecho    (ADC1_CH0)
const int sensorPins[5] = {S1, S2, S3, S4, S5};

// ===================== PID / LÍNEA =====================
int Black_Line = 2000;     // umbral inicial, calibrar en pista (0..4095)
int BaseSpeed   = 140;     // velocidad base (0..255)
float Kp = 20.0;
float Ki = 0.02;
float Kd = 12.0;
const float MAX_CONTROL = 120.0;
const int PWM_MAX = 255;

// ledc PWM config
const int PWM_FREQ = 2000;
const int PWM_RES  = 8;    // 8 bits
const int LEFT_CH  = 0;
const int RIGHT_CH = 1;

// runtime
float errorVal = 0.0, lastError = 0.0, integral = 0.0;
int sensorRaw[5];

// ===================== GY-31 (TCS3200) PINS (COLOR) =====================
// El sensor mira al FRENTE según indicas.
// Estos pines NO colisionan con los ADC ni con los pines de motores elegidos.
#define COLOR_S0 19     // escala frecuencia
#define COLOR_S1 23
#define COLOR_S2 16     // filtro colores
#define COLOR_S3 5
#define COLOR_OUT 17    // salida square wave -> pulseIn
// Nota: estos pines fueron tomados del código original del GY-31 que compartiste
// y verifiqué que no colisionan con los ADC de línea ni con los pines de motor.


// ===================== BUZZER =====================
#define BUZZER_PIN 4    // pin para señal del buzzer (SIG). VCC/GND del buzzer conectados al suministro adecuado.
// Comentario: mantuve buzzer en GPIO4 como en tu código de GY-31. No hay conflicto con otros pines.

// ===================== UMBRALES COLOR (ajustables) =====================
// Los valores se obtienen midiendo pulseIn(sensorOut, LOW) -> duración en microsegundos.
// Ajusta en tu entorno real.
// - Para NEGRO usamos valores MUY ALTOS (poco reflejo => periodo largo).
// - Para PLATEADO usamos valores bajos y los tres canales similares.
const int TH_BLACK = 3000;  // si red/green/blue > TH_BLACK => NEGRO (valor orientativo)
const int TH_SILVER_MAX = 1200; // si valores < este y parecidos => plateado
const int TH_SILVER_DIFF = 400; // tolerancia diferencia entre RGB para considerar gris/plateado

// ===================== PROTOTIPOS =====================
void setMotorSidePWM(int leftPWM, int rightPWM);
void stopAllMotors();
int safeAnalogRead(int pin);

int readColorChannel(bool s2State, bool s3State);
void activarBuzzerShort();

void setup() {
  Serial.begin(115200);
  delay(50);

  // ===== Motores =====
  pinMode(LEFT_DIR_A, OUTPUT);
  pinMode(LEFT_DIR_B, OUTPUT);
  pinMode(RIGHT_DIR_A, OUTPUT);
  pinMode(RIGHT_DIR_B, OUTPUT);

  // Configurar canales PWM (ledc)
  ledcSetup(LEFT_CH, PWM_FREQ, PWM_RES);
  ledcSetup(RIGHT_CH, PWM_FREQ, PWM_RES);
  ledcAttachPin(LEFT_PWM_PIN, LEFT_CH);
  ledcAttachPin(RIGHT_PWM_PIN, RIGHT_CH);

  stopAllMotors();
  delay(50);

  // ===== Sensores línea (ADC) =====
  for (int i = 0; i < 5; ++i) {
    pinMode(sensorPins[i], INPUT); // ADC pins, ok usar INPUT
  }

  // ===== GY-31 (color) =====
  pinMode(COLOR_S0, OUTPUT);
  pinMode(COLOR_S1, OUTPUT);
  pinMode(COLOR_S2, OUTPUT);
  pinMode(COLOR_S3, OUTPUT);
  pinMode(COLOR_OUT, INPUT);

  // Selección escala de frecuencia del TCS3200 (100%) -> S0=HIGH, S1=LOW
  digitalWrite(COLOR_S0, HIGH);
  digitalWrite(COLOR_S1, LOW);

  // ===== Buzzer =====
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.println("Iniciado: ESP32 PID Line Follower + GY-31 front-color (buzzer on black/silver)");
  Serial.println("Calibra Black_Line y umbrales de color en pista real.");
}

// lectura con protección (ADC ESP32 0..4095)
int safeAnalogRead(int pin) {
  return analogRead(pin); // ADC1 pins 32..39 ok
}

// ===================== LOOP PRINCIPAL =====================
void loop() {
  // ---- LECTURA SENSORES LÍNEA ----
  for (int i = 0; i < 5; ++i) {
    sensorRaw[i] = safeAnalogRead(sensorPins[i]);
  }

  // ---- Posición ponderada ----
  float weightSum = 0.0;
  float posSum = 0.0;
  for (int i = 0; i < 5; ++i) {
    float weight = float(Black_Line - sensorRaw[i]);
    if (weight > 0) {
      float pos = float(i - 2); // -2..+2
      posSum += weight * pos;
      weightSum += weight;
    }
  }

  bool lostLine = false;
  if (weightSum > 0.01) {
    errorVal = posSum / weightSum;
  } else {
    lostLine = true;
    if (lastError < 0) errorVal = -2.0;
    else errorVal = 2.0;
  }

  // ---- PID (suave) ----
  integral += errorVal;
  const float INTEGRAL_LIMIT = 100.0;
  if (integral > INTEGRAL_LIMIT) integral = INTEGRAL_LIMIT;
  if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;

  float derivative = errorVal - lastError;
  float control = Kp * errorVal + Ki * integral + Kd * derivative;
  if (control > MAX_CONTROL) control = MAX_CONTROL;
  if (control < -MAX_CONTROL) control = -MAX_CONTROL;
  lastError = errorVal;

  // ---- Calcula velocidades tanque ----
  float leftSpeedF  = float(BaseSpeed) - control;
  float rightSpeedF = float(BaseSpeed) + control;

  if (lostLine) {
    float searchSpeed = float(BaseSpeed) * 0.4;
    if (errorVal < 0) {
      leftSpeedF  = -searchSpeed;
      rightSpeedF =  searchSpeed;
    } else {
      leftSpeedF  =  searchSpeed;
      rightSpeedF = -searchSpeed;
    }
  }

  int leftPWM  = int(constrain(leftSpeedF,  -PWM_MAX, PWM_MAX));
  int rightPWM = int(constrain(rightSpeedF, -PWM_MAX, PWM_MAX));

  setMotorSidePWM(leftPWM, rightPWM);

  // ---- LECTURA SENSOR COLOR (GY-31) ----
  // Leemos R, G, B como duraciones (pulseIn). Esto bloquea brevemente (microsegundos a ms)
  int redDur   = readColorChannel(LOW, LOW);   // filtro rojo
  int greenDur = readColorChannel(HIGH, HIGH); // filtro verde
  int blueDur  = readColorChannel(LOW, HIGH);  // filtro azul

  // ---- Detección simple ----
  bool isBlack = (redDur > TH_BLACK && greenDur > TH_BLACK && blueDur > TH_BLACK);
  bool isSilver = (abs(redDur - greenDur) < TH_SILVER_DIFF &&
                   abs(greenDur - blueDur) < TH_SILVER_DIFF &&
                   redDur < TH_SILVER_MAX);

  if (isBlack) {
    Serial.println("COLOR: NEGRO detectado -> beep");
    activarBuzzerShort();
  } else if (isSilver) {
    Serial.println("COLOR: PLATEADO detectado -> beep");
    activarBuzzerShort();
  } else {
    // no hacemos nada con buzzer (silencio)
  }

  // ---- Debug / Telemetría ----
  Serial.print("Line Raw: ");
  for (int i = 0; i < 5; ++i) {
    Serial.print(sensorRaw[i]); Serial.print(" ");
  }
  Serial.print(" | err: "); Serial.print(errorVal, 3);
  Serial.print(" ctrl: "); Serial.print(control, 3);
  Serial.print(" L: "); Serial.print(leftPWM);
  Serial.print(" R: "); Serial.print(rightPWM);

  Serial.print(" | ColorDur (R,G,B): ");
  Serial.print(redDur); Serial.print(",");
  Serial.print(greenDur); Serial.print(",");
  Serial.print(blueDur);

  Serial.println();
  delay(10); // ciclo rápido
}

// ===================== FUNCIONES AUXILIARES =====================
void setMotorSidePWM(int leftPWM, int rightPWM) {
  // LEFT side
  if (leftPWM > 0) {
    digitalWrite(LEFT_DIR_A, HIGH);
    digitalWrite(LEFT_DIR_B, LOW);
  } else if (leftPWM < 0) {
    digitalWrite(LEFT_DIR_A, LOW);
    digitalWrite(LEFT_DIR_B, HIGH);
  } else {
    // brake (ambos HIGH) - cambiar si prefieres free-run
    digitalWrite(LEFT_DIR_A, HIGH);
    digitalWrite(LEFT_DIR_B, HIGH);
  }

  // RIGHT side
  if (rightPWM > 0) {
    digitalWrite(RIGHT_DIR_A, HIGH);
    digitalWrite(RIGHT_DIR_B, LOW);
  } else if (rightPWM < 0) {
    digitalWrite(RIGHT_DIR_A, LOW);
    digitalWrite(RIGHT_DIR_B, HIGH);
  } else {
    digitalWrite(RIGHT_DIR_A, HIGH);
    digitalWrite(RIGHT_DIR_B, HIGH);
  }

  int leftAbs = abs(leftPWM);
  int rightAbs = abs(rightPWM);
  leftAbs = constrain(leftAbs, 0, PWM_MAX);
  rightAbs = constrain(rightAbs, 0, PWM_MAX);

  ledcWrite(LEFT_CH, leftAbs);
  ledcWrite(RIGHT_CH, rightAbs);
}

void stopAllMotors() {
  setMotorSidePWM(0, 0);
}

// Lee un canal de color del TCS3200 (GY-31)
// s2State/s3State configuran el filtro del chip
// Devuelve la duración del pulso LOW en microsegundos (pulseIn)
int readColorChannel(bool s2State, bool s3State) {
  digitalWrite(COLOR_S2, s2State);
  digitalWrite(COLOR_S3, s3State);
  // dejar estabilizar (si quieres reducir tiempo prueba 20..50 ms)
  delay(50);
  // pulseIn(timeout) -> si no hay pulso puede tardar mucho; uso timeout de 20000 us (20 ms)
  unsigned long dur = pulseIn(COLOR_OUT, LOW, 20000); // microsegundos
  if (dur == 0) {
    // si timeout -> asignar un valor alto para evitar falsas detecciones de plata
    return 4000;
  }
  return (int)dur;
}

// Activar buzzer con pitido corto (no bloqueante crítico)
void activarBuzzerShort() {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(150);
  digitalWrite(BUZZER_PIN, LOW);
}
