#include <Arduino.h>

//#include <vehicle.h>
//MOTORES IZQUIERDOS
#define LeftSpeed 6    // Left PWM pin connect MODEL-X ENB
#define LeftMotorDirPin1_rear  9    //Left Motor direction pin 1 to MODEL-X IN3 
#define LeftMotorDirPin2_rear  10   //Left Motor direction pin 1 to MODEL-X IN4 
#define LeftMotorDirPin1_front  11    //Left Motor direction pin 1 to MODEL-X IN3 
#define LeftMotorDirPin2_front  12   //Left Motor direction pin 1 to MODEL-X IN4 
//MOTORES DERECHOS
#define RightSpeed 5    //  RIGHT PWM pin connect MODEL-X ENA
#define RightMotorDirPin1_rear  13    //Right Motor direction pin 1 to MODEL-X IN1 
#define RightMotorDirPin2_rear  14    //Right Motor direction pin 2 to MODEL-X IN2
#define RightMotorDirPin1_front  15    //Right Motor direction pin 1 to MODEL-X IN1 
#define RightMotorDirPin2_front  16   //Right Motor direction pin 2 to MODEL-X IN2

//IR SENSORES
#define S1 32  // Sensor extremo izquierdo
#define S2 33  // Sensor izquierdo
#define S3 34  // Sensor central
#define S4 35  // Sensor derecho
#define S5 36  // Sensor extremo derecho


// ===== Parámetros ajustables =====
int Black_Line = 2000;   // Umbral entre blanco y negro
int BaseSpeed = 200;     // Velocidad base
float Kp = 25;           // Ganancia proporcional
float Ki = 0.0;          // Ganancia integral
float Kd = 15;           // Ganancia derivativa

// ===== Variables internas =====
float error = 0, lastError = 0, integral = 0;
int sensor[5];


//vehicle myCar;
void Mycar_init()
{
  pinMode(RightMotorDirPin1_front, OUTPUT);
  pinMode(RightMotorDirPin2_front, OUTPUT); 
  pinMode(RightMotorDirPin1_rear, OUTPUT);
  pinMode(RightMotorDirPin2_rear, OUTPUT);
  pinMode(RightSpeed , OUTPUT); 

 
  pinMode(LeftMotorDirPin1_front, OUTPUT);
  pinMode(LeftMotorDirPin2_front, OUTPUT); 
  pinMode(LeftMotorDirPin1_rear, OUTPUT);
  pinMode(LeftMotorDirPin2_rear, OUTPUT);

  pinMode(LeftSpeed, OUTPUT);  


}
 //Motor control
void myCar_SetSpeed()
  {


  }

void stop_Stop()    //Stop
{
  digitalWrite(RightMotorDirPin1_front, LOW);
  digitalWrite(RightMotorDirPin2_front,LOW);
  digitalWrite(LeftMotorDirPin1_front,LOW);
  digitalWrite(LeftMotorDirPin2_front,LOW);
  digitalWrite(RightMotorDirPin1_rear, LOW);
  digitalWrite(RightMotorDirPin2_rear,LOW);
  digitalWrite(LeftMotorDirPin1_rear,LOW);
  digitalWrite(LeftMotorDirPin2_rear,LOW);
}

void setup() {
  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(S4, INPUT);
  pinMode(S5, INPUT);
  Serial.begin(9600);
  //Pins initialize
  Mycar_init();
  stop_Stop();
}

void loop() {
  // === Leer sensores ===
  sensor[0] = analogRead(S1);
  sensor[1] = analogRead(S2);
  sensor[2] = analogRead(S3);
  sensor[3] = analogRead(S4);
  sensor[4] = analogRead(S5);

  // === Calcular posición de la línea ===
  float sum = 0, count = 0;
  for (int i = 0; i < 5; i++) {
    if (sensor[i] < Black_Line) { // línea detectada
      sum += (i - 2); // -2, -1, 0, +1, +2
      count++;
    }
  }

  if (count > 0) {
    error = sum / count;  // posición promedio de la línea
  } else {
    // Pérdida de línea
    if (lastError < 0)
      error = -2; // Gira a la izquierda para buscar línea
    else
      error = 2;  // Gira a la derecha
  }

  // === Control PID ===
  integral += error;
  float derivative = error - lastError;
  float control = Kp * error + Ki * integral + Kd * derivative;

  lastError = error;

  // === Ajustar velocidades ===
  float leftSpeed = BaseSpeed - control ;
  float rightSpeed = BaseSpeed + control ;

  // Limitar velocidades
  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);

  // === Mover vehículo ===
   //MOTORES IZQUIERDOS
   digitalWrite(LeftMotorDirPin1_front,HIGH);
   digitalWrite(LeftMotorDirPin2_front,HIGH);
   digitalWrite(LeftMotorDirPin1_rear,HIGH);
   digitalWrite(LeftMotorDirPin2_rear,HIGH);
   analogWrite(LeftSpeed,leftSpeed);
 
 //MOTORES DERECHOS
   digitalWrite(RightMotorDirPin1_front,HIGH); 
   digitalWrite(RightMotorDirPin2_front,HIGH);
   digitalWrite(RightMotorDirPin1_rear,HIGH); 
   digitalWrite(RightMotorDirPin2_rear,HIGH);
   analogWrite(RightSpeed,rightSpeed);


  // === Monitoreo ===
  Serial.print("Error: "); Serial.print(error);
  Serial.print(" | Control: "); Serial.println(control);
  delay(10);
  
}