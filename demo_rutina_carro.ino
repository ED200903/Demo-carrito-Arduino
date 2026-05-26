/*
 *  CONTROL DE MOTORES DC CON ENCODER + PID
 *  Demo autonomo: arranca solo al encender, no necesita monitor serial.

 * Al encender el Arduino:
 *   1. Espera 3 segundos (DEMO_DELAY_INICIAL) para que pongas el carro en piso.
 *   2. Ejecuta la rutina completa una sola vez.
 *   3. Se detiene al terminar.
 * Para volver a ejecutar: apaga y enciende, o presiona reset en el Arduino.
 *
 * PINOUT (Arduino Nano + L298N):
 *   Motor izquierdo:  ENC_A=D2  ENC_B=D4  PWM=D6  IN1=D7  IN2=D8
 *   Motor derecho:    ENC_A=D3  ENC_B=D5  PWM=D9  IN1=D10 IN2=D11
 */

// ====================== PARAMETROS AJUSTABLES =================================
#define WHEEL_DIAMETER_MM    70.0    // Diametro de la rueda en mm
#define WHEEL_SEPARATION_MM  170.0   // Distancia entre el centro de las dos ruedas
#define ENC_TICKS_POR_REV    495.0   // Ticks del encoder por vuelta completa

#define DEMO_RPM_AVANCE      70.0    // Velocidad en lineas rectas
#define DEMO_RPM_GIRO        50.0    // Velocidad en pivotes

#define DEMO_DELAY_INICIAL   3000    // ms de espera antes de arrancar

// Constantes PID
double Kp = 4.0;
double Ki = 0.7;
double Kd = 0.0;

#define PID_FREC 30
const int PID_INTERVAL = 1000 / PID_FREC;

// ====================== PINOUT ===============================================
#define ENC_IZQ_A 2
#define ENC_IZQ_B 4
#define ENC_DER_A 3
#define ENC_DER_B 5

#define MOTOR_IZQ_PWM 6
#define MOTOR_IZQ_IN1 7
#define MOTOR_IZQ_IN2 8
#define MOTOR_DER_PWM 9
#define MOTOR_DER_IN3 10
#define MOTOR_DER_IN4 11

// ====================== VARIABLES GLOBALES ===================================
volatile long IZQ_enc_pos = 0;     // Contador de ticks rueda izquierda (ISR)
volatile long DER_enc_pos = 0;     // Contador de ticks rueda derecha   (ISR)

long prev_enc_IZQ = 0;
long prev_enc_DER = 0;

double target_rpm_IZQ = 0;         // RPM objetivo
double target_rpm_DER = 0;
double input_rpm_IZQ = 0;          // RPM real medida
double input_rpm_DER = 0;

double error_integral_IZQ = 0;
double error_integral_DER = 0;
double last_error_IZQ = 0;
double last_error_DER = 0;

unsigned long lastPID_t = 0;
bool use_pid = false;


// ====================== SETUP ================================================
void setup() {
  Serial.begin(57600);

  pinMode(MOTOR_IZQ_PWM, OUTPUT);
  pinMode(MOTOR_IZQ_IN1, OUTPUT);
  pinMode(MOTOR_IZQ_IN2, OUTPUT);
  pinMode(MOTOR_DER_PWM, OUTPUT);
  pinMode(MOTOR_DER_IN3, OUTPUT);
  pinMode(MOTOR_DER_IN4, OUTPUT);

  pinMode(ENC_IZQ_A, INPUT_PULLUP);
  pinMode(ENC_IZQ_B, INPUT_PULLUP);
  pinMode(ENC_DER_A, INPUT_PULLUP);
  pinMode(ENC_DER_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC_IZQ_A), doEncoderIzq, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_DER_A), doEncoderDer, RISING);

  stopMotors();

  Serial.println(F("Arduino listo. Iniciando demo en 3s..."));
  delay(DEMO_DELAY_INICIAL);

  // Aqui se ejecuta el demo una sola vez
  rutinaDemo();
}

// ====================== LOOP =================================================
void loop() {
  // El demo se ejecuta una vez al encender desde setup().
  // Despues los motores quedan detenidos y este loop no hace nada.
  // Para repetir: presiona el boton RESET del Arduino o apaga y enciende.
}


// ====================== RUTINA DEL DEMO ======================================
// Esta es la unica secuencia que se ejecuta. Modifica las instrucciones para
//   avanzar(mm)              - linea recta hacia adelante
//   retroceder(mm)           - linea recta en reversa
//   girarDerecha(grados)     - pivote a la derecha (en su propio eje)
//   girarIzquierda(grados)   - pivote a la izquierda
//   pausar(ms)               - detener un momento

void rutinaDemo() {
  Serial.println(F("=== DEMO INICIADO ==="));

  for (int i = 0; i < 4; i++) {
    avanzar(250);          // 30 cm cada lado
    pausar(500);
    girarDerecha(89);
    pausar(500);
  }

  girarDerecha(45);
  pausar(500);
  avanzar(350);
  pausar(500);
  girarDerecha(134);
  pausar(500);
  
  avanzar(250);
  pausar(500);
  girarDerecha(134);
  pausar(500);
  avanzar(175);
  pausar(500);
  girarIzquierda(89);
  pausar(500);
  avanzar(175);
  pausar(500);
  girarDerecha(134);
  pausar(500);

  for (int i = 0; i < 4; i++) {
    avanzar(250);          
    pausar(500);
    girarDerecha(89);
    pausar(500);
  }
  


  stopMotors();
  Serial.println(F("=== DEMO COMPLETADO ==="));
}


// ====================== MOVIMIENTOS BASICOS ==================================
void avanzar(int mm) {
  Serial.print(F("  > AVANZAR "));   Serial.print(mm); Serial.println(F(" mm"));
  target_rpm_IZQ = DEMO_RPM_AVANCE;
  target_rpm_DER = DEMO_RPM_AVANCE;
  resetPIDvars();
  use_pid = true;
  esperarTicks(mmAticks(mm));
}

void retroceder(int mm) {
  Serial.print(F("  > RETROCEDER ")); Serial.print(mm); Serial.println(F(" mm"));
  target_rpm_IZQ = -DEMO_RPM_AVANCE;
  target_rpm_DER = -DEMO_RPM_AVANCE;
  resetPIDvars();
  use_pid = true;
  esperarTicks(mmAticks(mm));
}

void girarDerecha(int grados) {
  Serial.print(F("  > GIRAR DERECHA "));   Serial.print(grados); Serial.println(F(" grados"));
  // Pivote: izquierda adelante, derecha atras
  target_rpm_IZQ =  DEMO_RPM_GIRO;
  target_rpm_DER = -DEMO_RPM_GIRO;
  resetPIDvars();
  use_pid = true;
  esperarTicks(gradosATicks(grados));
}

void girarIzquierda(int grados) {
  Serial.print(F("  > GIRAR IZQUIERDA ")); Serial.print(grados); Serial.println(F(" grados"));
  // Pivote: izquierda atras, derecha adelante
  target_rpm_IZQ = -DEMO_RPM_GIRO;
  target_rpm_DER =  DEMO_RPM_GIRO;
  resetPIDvars();
  use_pid = true;
  esperarTicks(gradosATicks(grados));
}

void pausar(int ms) {
  stopMotors();
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)ms) {
    actualizarPID();
  }
}

// Espera bloqueante hasta que las dos ruedas hayan recorrido el objetivo
void esperarTicks(long objetivo) {
  long inicio_izq = IZQ_enc_pos;
  long inicio_der = DER_enc_pos;
  unsigned long t0 = millis(); 

  while (true) {
    actualizarPID();

    long delta_izq = abs(IZQ_enc_pos - inicio_izq);
    long delta_der = abs(DER_enc_pos - inicio_der);
    if ((delta_izq + delta_der) / 2 >= objetivo){

      unsigned long duracion = millis() - t0;
      float vueltas_izq = delta_izq / ENC_TICKS_POR_REV;
      float vueltas_der = delta_der / ENC_TICKS_POR_REV;
      float rpm_prom_izq = vueltas_izq * 60000.0 / duracion;
      float rpm_prom_der = vueltas_der * 60000.0 / duracion;

      // ------  resumen al final del recorrido --------
      Serial.print(F("    Tiempo: ")); Serial.print(duracion); Serial.println(F(" ms"));
      Serial.print(F("    Ticks recorridos: "));
      Serial.print(delta_izq); Serial.print(F(" / ")); Serial.println(delta_der);
      Serial.print(F("    Vueltas de rueda: "));
      Serial.print(vueltas_izq, 2); Serial.print(F(" / ")); Serial.println(vueltas_der, 2);
      Serial.print(F("    RPM promedio: "));
      Serial.print(rpm_prom_izq, 1); Serial.print(F(" / ")); Serial.println(rpm_prom_der, 1);
      
      return;
    } 
  }
}


// ====================== ODOMETRIA (conversiones) =============================
// Cuantos ticks debe recorrer cada rueda para avanzar X mm
long mmAticks(int mm) {
  return (long)((mm / (PI * WHEEL_DIAMETER_MM)) * ENC_TICKS_POR_REV);
}

// Cuantos ticks debe recorrer cada rueda para girar X grados en pivote
long gradosATicks(int grados) {
  float arco_mm = (grados * PI / 180.0) * (WHEEL_SEPARATION_MM / 2.0);
  return (long)((arco_mm / (PI * WHEEL_DIAMETER_MM)) * ENC_TICKS_POR_REV);
}


// ====================== PID ==================================================
void actualizarPID() {
  unsigned long ahora = millis();
  if (ahora - lastPID_t < (unsigned long)PID_INTERVAL) return;
  lastPID_t = ahora;

  long ticks_izq = IZQ_enc_pos - prev_enc_IZQ;
  long ticks_der = DER_enc_pos - prev_enc_DER;
  prev_enc_IZQ = IZQ_enc_pos;
  prev_enc_DER = DER_enc_pos;

  input_rpm_IZQ = (ticks_izq * PID_FREC * 60.0) / ENC_TICKS_POR_REV;
  input_rpm_DER = (ticks_der * PID_FREC * 60.0) / ENC_TICKS_POR_REV;

  static unsigned long ultimaImpresion = 0;
  if (use_pid && ahora - ultimaImpresion >= 200) {
    ultimaImpresion = ahora;
    Serial.print(F("RPM  obj="));   Serial.print(target_rpm_IZQ, 1);
    Serial.print(F("  izq="));      Serial.print(input_rpm_IZQ, 1);
    Serial.print(F("  der="));      Serial.print(input_rpm_DER, 1);
    Serial.print(F("  ticks: "));   Serial.print(IZQ_enc_pos);
    Serial.print(F(" / "));         Serial.println(DER_enc_pos);
  }

  if (!use_pid) return;

  // PID izquierdo
  double err_izq = target_rpm_IZQ - input_rpm_IZQ;
  error_integral_IZQ = constrain(error_integral_IZQ + err_izq, -1000, 1000);
  double pwm_izq = Kp*err_izq + Ki*error_integral_IZQ + Kd*(err_izq - last_error_IZQ);
  last_error_IZQ = err_izq;

  // PID derecho
  double err_der = target_rpm_DER - input_rpm_DER;
  error_integral_DER = constrain(error_integral_DER + err_der, -1000, 1000);
  double pwm_der = Kp*err_der + Ki*error_integral_DER + Kd*(err_der - last_error_DER);
  last_error_DER = err_der;

  setMotorSpeed(0, constrain((int)pwm_izq, -255, 255));
  setMotorSpeed(1, constrain((int)pwm_der, -255, 255));
}

void resetPIDvars() {
  error_integral_IZQ = 0;
  error_integral_DER = 0;
  last_error_IZQ = 0;
  last_error_DER = 0;
}


// ====================== DRIVER L298N =========================================
void setMotorSpeed(int motor, int speed) {
  int pwmPin, in1, in2;

  if (motor == 0) {
    pwmPin = MOTOR_IZQ_PWM; in1 = MOTOR_IZQ_IN1; in2 = MOTOR_IZQ_IN2;
  } else {
    pwmPin = MOTOR_DER_PWM; in1 = MOTOR_DER_IN3; in2 = MOTOR_DER_IN4;
  }

  if      (speed > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }

  analogWrite(pwmPin, abs(speed));
}

void stopMotors() {
  setMotorSpeed(0, 0);
  setMotorSpeed(1, 0);
  use_pid = false;
}


// ====================== INTERRUPCIONES DEL ENCODER ===========================
void doEncoderIzq() {
  if (digitalRead(ENC_IZQ_B) == LOW) IZQ_enc_pos++;
  else                                IZQ_enc_pos--;
}

void doEncoderDer() {
  if (digitalRead(ENC_DER_B) == LOW) DER_enc_pos++;
  else                                DER_enc_pos--;
}
