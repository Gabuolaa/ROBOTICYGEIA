/*
  ESP32 - Seguidor de línea 5 sensores + PID (suave)
  Control de 4 motores con 2x L298N (uno por lado, jumpers ENA/ENB quitados)
  PWM por ledc (ESP32)
  
  Pines usados (puedes cambiarlos si lo necesitas):
    Left PWM  -> GPIO 25 (ENB del driver izquierdo)
    Left DIRs -> GPIO 26, 27
    Right PWM -> GPIO 14 (ENA del driver derecho)
    Right DIRs-> GPIO 12, 13

    Sensores analógicos:
    S1 -> GPIO 32
    S2 -> GPIO 33
    S3 -> GPIO 34
    S4 -> GPIO 35
    S5 -> GPIO 36

  Ajustes iniciales recomendados:
    - Ejecuta en pista y ajusta Black_Line con Serial.print de sensores.
    - Empieza con BaseSpeed moderado y ajusta Kp/Kd.
*/

#include <Arduino.h>

// ===== Pines motores (ESP32) =====
const int LEFT_PWM_PIN  = 12; // ENB - driver izquierdo PWM
const int LEFT_DIR_A    = 13; // IN1 (izq front)
const int LEFT_DIR_B    = 14; // IN2 (izq front)
const int LEFT_DIR_C    = 33; // IN3 (izq rear)  <-- cambiado si ocupas otro pin, pero usaré los dos previos para ambos motores
const int LEFT_DIR_D    = 32; // IN4 (izq rear)  // **Si no tienes pines suficientes, adapta**

const int RIGHT_PWM_PIN = 25; // ENA - driver derecho PWM
const int RIGHT_DIR_A   = 26; // IN1 (der front)
const int RIGHT_DIR_B   = 27; // IN2 (der front)
const int RIGHT_DIR_C   = 15; // IN3 (der rear)
const int RIGHT_DIR_D   = 2;  // IN4 (der rear)

// Nota: si tus pines reales difieren, cámbialos arriba. Asegúrate que no colisionen con flash/boot pins.

// ===== Pines sensores (ADC) =====
const int S1 = 32; // extremo izquierdo  (ADC1_CH4)
const int S2 = 33; // izquierdo          (ADC1_CH5)
const int S3 = 34; // centro             (ADC1_CH6) - entrada only
const int S4 = 35; // derecho            (ADC1_CH7) - entrada only
const int S5 = 36; // extremo derecho    (ADC1_CH0)

const int sensorPins[5] = {S1, S2, S3, S4, S5};

// ===== PID y línea =====
int Black_Line = 2000;     // umbral inicial (0..4095 en ESP32 ADC) -> calibrar en pista
int BaseSpeed   = 140;     // velocidad base (0..255). Ajusta según necesidad
float Kp = 20.0;           // proporcional (inicio suave)
float Ki = 0.02;           // integral (muy pequeño para evitar windup)
float Kd = 12.0;           // derivativo

// Límites del controlador
const float MAX_CONTROL = 120.0;   // control máximo (reduce agresividad)
const int PWM_MAX = 255;           // resolución 8-bit

// ===== ledc (PWM) configuración =====
const int PWM_FREQ = 2000;
const int PWM_RES  = 8;    // 8 bits -> 0..255
const int LEFT_CH  = 0;
const int RIGHT_CH = 1;

// ===== Variables runtime =====
float errorVal = 0.0, lastError = 0.0, integral = 0.0;
int sensorRaw[5];

void setMotorSidePWM(int leftPWM, int rightPWM);
void stopAllMotors();
int safeAnalogRead(int pin);

void setup() {
  Serial.begin(115200);

  // Pines dirección como salida
  pinMode(LEFT_DIR_A, OUTPUT);
  pinMode(LEFT_DIR_B, OUTPUT);
  pinMode(LEFT_DIR_C, OUTPUT);
  pinMode(LEFT_DIR_D, OUTPUT);

  pinMode(RIGHT_DIR_A, OUTPUT);
  pinMode(RIGHT_DIR_B, OUTPUT);
  pinMode(RIGHT_DIR_C, OUTPUT);
  pinMode(RIGHT_DIR_D, OUTPUT);

  // Sensores - entradas (ADC)
  for (int i = 0; i < 5; ++i) {
    pinMode(sensorPins[i], INPUT);
  }

  // Configurar canales PWM (ledc)
  ledcSetup(LEFT_CH, PWM_FREQ, PWM_RES);
  ledcSetup(RIGHT_CH, PWM_FREQ, PWM_RES);
  ledcAttachPin(LEFT_PWM_PIN, LEFT_CH);
  ledcAttachPin(RIGHT_PWM_PIN, RIGHT_CH);

  // Asegurar motores apagados
  stopAllMotors();
  delay(200);
  Serial.println("Iniciado: ESP32 PID Line Follower (suave)");
  Serial.println("Calibra Black_Line leyendo sensores en la pista real.");
}

// lectura con protección (ADC ESP32 0..4095)
int safeAnalogRead(int pin) {
  // Si usas ADC1 pins 32..39 pueden usarse directamente con analogRead
  return analogRead(pin); // devuelve 0..4095
}

void loop() {
  // --- Leer sensores ---
  for (int i = 0; i < 5; ++i) {
    sensorRaw[i] = safeAnalogRead(sensorPins[i]);
  }

  // --- Calcular posición ponderada ---
  float weightSum = 0.0;
  float posSum = 0.0;
  // posiciones: -2, -1, 0, +1, +2
  for (int i = 0; i < 5; ++i) {
    float weight = float(Black_Line - sensorRaw[i]); // mayor peso si lectura << Black_Line (mas oscura = linea)
    if (weight > 0) {
      float pos = float(i - 2); // -2..+2
      posSum += weight * pos;
      weightSum += weight;
    }
  }

  bool lostLine = false;
  if (weightSum > 0.01) {
    errorVal = posSum / weightSum; // posición ponderada relativa al centro
  } else {
    // pérdida de línea -> buscar girando según última dirección
    lostLine = true;
    if (lastError < 0) errorVal = -2.0;
    else errorVal = 2.0;
  }

  // --- PID (suave) ---
  // anti-windup: limitar integral
  integral += errorVal;
  const float INTEGRAL_LIMIT = 100.0;
  if (integral > INTEGRAL_LIMIT) integral = INTEGRAL_LIMIT;
  if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;

  float derivative = errorVal - lastError;
  float control = Kp * errorVal + Ki * integral + Kd * derivative;

  // limitar control para evitar movimientos bruscos
  if (control > MAX_CONTROL) control = MAX_CONTROL;
  if (control < -MAX_CONTROL) control = -MAX_CONTROL;

  lastError = errorVal;

  // --- Calcular velocidades tipo tanque ---
  // left = base - control, right = base + control
  float leftSpeedF  = float(BaseSpeed) - control;
  float rightSpeedF = float(BaseSpeed) + control;

  // Si perdimos la linea, girar en sitio despacio buscando
  if (lostLine) {
    float searchSpeed = float(BaseSpeed) * 0.4; // lento y controlable
    if (errorVal < 0) {
      // gira a la izquierda -> left backward, right forward
      leftSpeedF  = -searchSpeed;
      rightSpeedF =  searchSpeed;
    } else {
      leftSpeedF  =  searchSpeed;
      rightSpeedF = -searchSpeed;
    }
  }

  // Convertir a int y limitar -PWM_MAX..PWM_MAX
  int leftPWM  = int(constrain(leftSpeedF,  -PWM_MAX, PWM_MAX));
  int rightPWM = int(constrain(rightSpeedF, -PWM_MAX, PWM_MAX));

  // Aplicar a motores (función maneja direcciones)
  setMotorSidePWM(leftPWM, rightPWM);

  // --- Debug: imprime valores para calibración / tuneo ---
  Serial.print("Raw: ");
  for (int i = 0; i < 5; ++i) {
    Serial.print(sensorRaw[i]); Serial.print(" ");
  }
  Serial.print(" | err: "); Serial.print(errorVal, 3);
  Serial.print(" ctrl: "); Serial.print(control, 3);
  Serial.print(" L: "); Serial.print(leftPWM);
  Serial.print(" R: "); Serial.println(rightPWM);

  delay(10);
}

// =======================
// Motor helpers
// leftPWM & rightPWM are -255..+255. Positive = forward, Negative = backward.
// This function sets direction pins for BOTH motors on each side and writes PWM.
void setMotorSidePWM(int leftPWM, int rightPWM) {
  // === IZQUIERDA ===
  if (leftPWM > 0) {
    // forward
    digitalWrite(LEFT_DIR_A, HIGH);
    digitalWrite(LEFT_DIR_B, LOW);
    digitalWrite(LEFT_DIR_C, HIGH);
    digitalWrite(LEFT_DIR_D, LOW);
  } else if (leftPWM < 0) {
    // backward
    digitalWrite(LEFT_DIR_A, LOW);
    digitalWrite(LEFT_DIR_B, HIGH);
    digitalWrite(LEFT_DIR_C, LOW);
    digitalWrite(LEFT_DIR_D, HIGH);
  } else {
    // brake (ambos HIGH) - si prefieres free-run usa LOW/LOW
    digitalWrite(LEFT_DIR_A, HIGH);
    digitalWrite(LEFT_DIR_B, HIGH);
    digitalWrite(LEFT_DIR_C, HIGH);
    digitalWrite(LEFT_DIR_D, HIGH);
  }

  // === DERECHA ===
  if (rightPWM > 0) {
    digitalWrite(RIGHT_DIR_A, HIGH);
    digitalWrite(RIGHT_DIR_B, LOW);
    digitalWrite(RIGHT_DIR_C, HIGH);
    digitalWrite(RIGHT_DIR_D, LOW);
  } else if (rightPWM < 0) {
    digitalWrite(RIGHT_DIR_A, LOW);
    digitalWrite(RIGHT_DIR_B, HIGH);
    digitalWrite(RIGHT_DIR_C, LOW);
    digitalWrite(RIGHT_DIR_D, HIGH);
  } else {
    digitalWrite(RIGHT_DIR_A, HIGH);
    digitalWrite(RIGHT_DIR_B, HIGH);
    digitalWrite(RIGHT_DIR_C, HIGH);
    digitalWrite(RIGHT_DIR_D, HIGH);
  }

  // PWM (valor absoluto)
  int leftAbs = abs(leftPWM);
  int rightAbs = abs(rightPWM);

  leftAbs = constrain(leftAbs, 0, PWM_MAX);
  rightAbs = constrain(rightAbs, 0, PWM_MAX);

  // escribir PWM por ledc
  ledcWrite(LEFT_CH, leftAbs);
  ledcWrite(RIGHT_CH, rightAbs);
}

void stopAllMotors() {
  // freno
  setMotorSidePWM(0, 0);
}
