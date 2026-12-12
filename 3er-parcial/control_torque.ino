/*
  Control de torque por corriente - Arduino UNO
  Motor JGA25370 (12 V, 170 RPM) + L298N + ACS712-20A + encoder

  Idea: tau = Kt * (I - I0)  ->  I_objetivo = tau_objetivo / Kt + I0
  Un lazo PI ajusta el PWM para que la corriente medida siga a I_objetivo.

  Conexiones:
    L298N ENA -> D9 (PWM)   IN1 -> D7   IN2 -> D8
    Encoder A -> D2         Encoder B -> D3
    START -> D4 (a GND, con pull-up interno)   STOP -> D5 (a GND)
    ACS712 OUT -> A1
    GND comun entre Arduino, L298N, fuente y ACS712

  Comandos por serial (115200, terminar con Enter / Newline):
    t0.15   torque objetivo en N.m
    k0.35   Kt en N.m/A
    p60     Kp (PWM por A)
    i250    Ki (PWM por A.s)
    n0.10   I0, corriente sin carga en A (0 si no la usas)
    g1.02   factor de correccion de ganancia (compara con multimetro)
    z       recalibrar offset (motor detenido!)
    o120    modo lazo abierto con PWM fijo 0-255 (para calibrar / medir Kt)
    a       promedio de corriente durante 2 s (solo en lazo abierto o detenido)
    q25     guarda un punto para Kt: masa de 25 g colgada del brazo (mide 2 s)
    f       calcula Kt por ajuste lineal con los puntos guardados y lo aplica
    w       borra los puntos guardados
    s       iniciar lazo de torque     x   detener
    m0/m1/m2  formato de salida: 0 = Teleplot (>var:valor, para graficar)
                                 1 = una linea compacta cada 0.5 s (monitor serial)
                                 2 = una sola linea que se sobrescribe (PuTTY / terminal)
                                 3 = Serial Plotter del IDE: torque_obj y torque_est
                                 4 = Serial Plotter del IDE: corriente
    ?       mostrar parametros

  Teleplot: lineas con formato >variable:valor
*/

#include <Arduino.h>

// ===================== PINES =====================
const uint8_t PIN_ENA   = 9;
const uint8_t PIN_IN1   = 7;
const uint8_t PIN_IN2   = 8;
const uint8_t PIN_ENC_A = 2;
const uint8_t PIN_ENC_B = 3;
const uint8_t PIN_START = 4;
const uint8_t PIN_STOP  = 5;
const uint8_t PIN_ACS   = A1;

// ===================== PARAMETROS A AJUSTAR =====================
// Sensor de corriente
const float ACS_MV_PER_A  = 100.0;  // ACS712-20A = 100 mV/A (5A: 185, 30A: 66)
const float CURRENT_SIGN  = 1.0;    // pon -1.0 si la corriente sale negativa al avanzar
float corrGain            = 1.0;    // factor de correccion tras comparar con multimetro

// Motor  *** REEMPLAZA con tus valores medidos ***
float KT      = 0.2451; // N.m/A  hoja de datos: 3 kg.cm / 1.2 A (con 4 kg.cm: 0.3265). Ajusta con tu calibracion
float I_NOLOAD = 0.0;   // A      (corriente sin carga; 0 si usas tau = Kt*I)

// Controlador PI (unidades: PWM 0-255 por amperio)
float Kp = 60.0;
float Ki = 250.0;

// Seguridad
const float    I_MAX            = 0.9;   // A, corta si se mantiene arriba (bloqueo ~1.2 A a 12 V, ~1.0 A tras el L298N)
const uint16_t T_OVERCURRENT_MS = 2000;  // ms permitidos sobre I_MAX
const float    TAU_MAX          = 0.17;  // N.m, tope del torque objetivo (~0.8*I_MAX*Kt)
const uint8_t  PWM_MAX          = 255;

// Muestreo
const uint8_t  N_SAMPLES   = 32;    // lecturas ADC promediadas por ciclo
const uint16_t TS_MS       = 10;    // periodo del lazo de control
const uint16_t PRINT_MS    = 50;    // periodo de envio a Teleplot
const float    EMA_ALPHA   = 0.30;  // filtro exponencial de corriente (0-1)

// Encoder (solo para mostrar RPM, verifica los pulsos de tu motor)
const float COUNTS_PER_REV = 2464.0;  // 11 PPR x4 x relacion ~56 (VERIFICAR)

// Botones: true si el boton conecta el pin a GND (INPUT_PULLUP)
const bool BTN_ACTIVE_LOW = true;

// Calibracion de Kt con masas colgadas del brazo
const float R_BRAZO = 0.30;       // m, del centro del eje al punto donde cuelga la masa
const uint8_t MAX_PTS = 8;
float ptTau[MAX_PTS];             // torque m*g*r de cada punto (N.m)
float ptI[MAX_PTS];               // corriente promedio de cada punto (A)
uint8_t nPts = 0;

// ===================== VARIABLES =====================
enum Estado { IDLE, TORQUE, ABIERTO, FALLA };
Estado estado = IDLE;

float offsetCounts = 512.0;
float iFilt = 0.0;
float tauObj = 0.10;
float integral = 0.0;
uint8_t pwmOut = 0;
uint8_t pwmManual = 0;
uint8_t outMode = 1;   // 0 = Teleplot, 1 = linea compacta, 2 = linea que se sobrescribe
const char* const NOMBRE_ESTADO[] = {"IDLE", "TORQUE", "ABIERTO", "FALLA"};
uint32_t tOver = 0;
bool overActive = false;

volatile long encCount = 0;
volatile uint8_t encPrev = 0;
const int8_t ENC_TABLE[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
long encLast = 0;
float rpm = 0;

uint32_t tLoop = 0, tPrint = 0;
char cmdBuf[24];
uint8_t cmdLen = 0;

// ===================== ENCODER =====================
void encISR() {
  uint8_t s = ((PIND >> 1) & 0x02) | ((PIND >> 3) & 0x01);  // A=D2, B=D3
  encCount += ENC_TABLE[(encPrev << 2) | s];
  encPrev = s;
}

// ===================== MOTOR =====================
void motorForward(uint8_t pwm) {
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  analogWrite(PIN_ENA, pwm);
  pwmOut = pwm;
}

void motorStop() {
  analogWrite(PIN_ENA, 0);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  pwmOut = 0;
}

// ===================== SENSOR DE CORRIENTE =====================
// Promedio de N lecturas ADC (en cuentas)
float readCounts(uint16_t n) {
  uint32_t sum = 0;
  for (uint16_t i = 0; i < n; i++) sum += analogRead(PIN_ACS);
  return (float)sum / n;
}

// El ACS712 es ratiometrico: su salida y su sensibilidad escalan con Vcc,
// igual que el ADC (referencia = Vcc), por lo que Vcc se cancela y basta
// usar 5 V nominales en la conversion cuentas -> amperes.
float countsToAmps(float counts) {
  float mv = (counts - offsetCounts) * (5000.0 / 1023.0);
  return CURRENT_SIGN * corrGain * mv / ACS_MV_PER_A;
}

void calibrateOffset() {
  motorStop();
  delay(300);                       // deja asentar el sensor
  offsetCounts = readCounts(1000);  // ~110 ms
  Serial.print(F("Offset (cuentas): "));
  Serial.print(offsetCounts, 2);
  Serial.print(F("  = "));
  Serial.print(offsetCounts * 5000.0 / 1023.0, 1);
  Serial.println(F(" mV"));
}

// ===================== TELEPLOT =====================
void tele(const __FlashStringHelper* name, float v, uint8_t d = 3) {
  Serial.print('>');
  Serial.print(name);
  Serial.print(':');
  Serial.println(v, d);
}

// ===================== COMANDOS =====================
void printParams() {
  Serial.println(F("--- Parametros ---"));
  Serial.print(F("Kt="));    Serial.println(KT, 4);
  Serial.print(F("I0="));    Serial.println(I_NOLOAD, 3);
  Serial.print(F("Kp="));    Serial.println(Kp, 2);
  Serial.print(F("Ki="));    Serial.println(Ki, 2);
  Serial.print(F("gain=")); Serial.println(corrGain, 4);
  Serial.print(F("tau_obj=")); Serial.println(tauObj, 3);
  Serial.print(F("offset=")); Serial.println(offsetCounts, 2);
}

// Promedia la corriente durante 2 s (con corte si sube demasiado)
float measureAvg2s() {
  uint32_t t0 = millis();
  double sum = 0;
  uint32_t n = 0;
  while (millis() - t0 < 2000) {
    float s = countsToAmps(readCounts(N_SAMPLES));
    sum += s;
    n++;
    if (s > 1.3 * I_MAX) {
      motorStop();
      estado = IDLE;
      Serial.println(F("Sobrecorriente: motor detenido"));
      break;
    }
  }
  return (float)(sum / n);
}

void averageCurrent2s() {
  if (estado == TORQUE) {
    Serial.println(F("Usa 'a' en lazo abierto (o) o detenido, no en lazo de torque."));
    return;
  }
  float media = measureAvg2s();
  Serial.print(F("I_media (2 s) = "));
  Serial.print(media, 3);
  Serial.print(F(" A  (PWM="));
  Serial.print(pwmOut);
  Serial.println(F(")"));
}

// Guarda un punto (torque = m*g*r, corriente promedio de 2 s)
void addPoint(float masa_g) {
  if (estado == TORQUE) {
    Serial.println(F("Detén el lazo de torque (x) y usa lazo abierto (o)."));
    return;
  }
  if (masa_g <= 0) { Serial.println(F("Uso: q<masa en gramos>, ej. q25")); return; }
  if (nPts >= MAX_PTS) { Serial.println(F("Maximo de puntos. Usa w para borrar.")); return; }
  Serial.println(F("Midiendo 2 s..."));
  float i = measureAvg2s();
  float tau = masa_g / 1000.0 * 9.80665 * R_BRAZO;
  ptTau[nPts] = tau;
  ptI[nPts] = i;
  nPts++;
  Serial.print(F("Punto ")); Serial.print(nPts);
  Serial.print(F(":  m=")); Serial.print(masa_g, 1);
  Serial.print(F(" g  tau=")); Serial.print(tau, 4);
  Serial.print(F(" N.m  I=")); Serial.print(i, 3);
  Serial.println(F(" A"));
}

// Ajuste lineal tau = Kt*I + b (minimos cuadrados) y aplica Kt
void fitKt() {
  if (nPts < 2) { Serial.println(F("Necesitas al menos 2 puntos (q).")); return; }
  float n = nPts, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
  for (uint8_t k = 0; k < nPts; k++) {
    float x = ptI[k], y = ptTau[k];
    sx += x; sy += y; sxx += x * x; sxy += x * y; syy += y * y;
  }
  float den = n * sxx - sx * sx;
  if (fabs(den) < 1e-9) { Serial.println(F("Corrientes iguales: no se puede ajustar.")); return; }
  float kt = (n * sxy - sx * sy) / den;
  float b = (sy - kt * sx) / n;
  float ssTot = syy - sy * sy / n;
  float ssRes = 0;
  for (uint8_t k = 0; k < nPts; k++) {
    float e = ptTau[k] - (kt * ptI[k] + b);
    ssRes += e * e;
  }
  float r2 = (ssTot > 1e-12) ? 1.0 - ssRes / ssTot : 0.0;

  Serial.println(F("--- Ajuste de Kt ---"));
  Serial.println(F("  tau(N.m)   I(A)"));
  for (uint8_t k = 0; k < nPts; k++) {
    Serial.print(F("  ")); Serial.print(ptTau[k], 4);
    Serial.print(F("    ")); Serial.println(ptI[k], 3);
  }
  Serial.print(F("Kt (pendiente)   = ")); Serial.print(kt, 4); Serial.println(F(" N.m/A"));
  Serial.print(F("Ordenada b       = ")); Serial.print(b, 4);  Serial.println(F(" N.m"));
  Serial.print(F("Kt (por origen)  = ")); Serial.print(sxy / sxx, 4); Serial.println(F(" N.m/A"));
  Serial.print(F("R^2              = ")); Serial.println(r2, 4);
  if (kt > 0) {
    KT = kt;
    Serial.print(F("Kt aplicado: ")); Serial.println(KT, 4);
    Serial.println(F("Copia este valor a la constante KT del codigo para dejarlo fijo."));
  } else {
    Serial.println(F("Kt <= 0: revisa los datos, no se aplico."));
  }
}

void startTorque() {
  integral = 0;
  overActive = false;
  estado = TORQUE;
  Serial.println(F("Lazo de torque ACTIVO"));
}

void stopAll() {
  motorStop();
  integral = 0;
  estado = IDLE;
  Serial.println(F("Detenido"));
}

void parseCommand(char* s) {
  char c = s[0];
  float v = atof(s + 1);
  switch (c) {
    case 't': tauObj = constrain(v, 0.0, TAU_MAX);
              Serial.print(F("tau_obj=")); Serial.println(tauObj, 3); break;
    case 'k': if (v > 0) KT = v; Serial.print(F("Kt=")); Serial.println(KT, 4); break;
    case 'p': Kp = v; Serial.print(F("Kp=")); Serial.println(Kp); break;
    case 'i': Ki = v; Serial.print(F("Ki=")); Serial.println(Ki); break;
    case 'n': I_NOLOAD = v; Serial.print(F("I0=")); Serial.println(I_NOLOAD, 3); break;
    case 'g': if (v > 0) corrGain = v; Serial.print(F("gain=")); Serial.println(corrGain, 4); break;
    case 'z': calibrateOffset(); break;
    case 'o': pwmManual = (uint8_t)constrain(v, 0, PWM_MAX);
              estado = ABIERTO; overActive = false;
              motorForward(pwmManual);
              Serial.print(F("Lazo abierto PWM=")); Serial.println(pwmManual); break;
    case 'a': averageCurrent2s(); break;
    case 'm': outMode = (uint8_t)constrain(v, 0, 4);
              Serial.print(F("\nSalida modo ")); Serial.println(outMode); break;
    case 'q': addPoint(v); break;
    case 'f': fitKt(); break;
    case 'w': nPts = 0; Serial.println(F("Puntos borrados")); break;
    case 's': startTorque(); break;
    case 'x': stopAll(); break;
    case '?': printParams(); break;
    default: break;
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen) { cmdBuf[cmdLen] = 0; parseCommand(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ===================== BOTONES =====================
bool btnPressed(uint8_t pin) {
  bool raw = digitalRead(pin);
  return BTN_ACTIVE_LOW ? !raw : raw;
}

void handleButtons() {
  static bool lastStart = false, lastStop = false;
  static uint32_t tBtn = 0;
  if (millis() - tBtn < 30) return;  // antirrebote simple
  tBtn = millis();
  bool st = btnPressed(PIN_START), sp = btnPressed(PIN_STOP);
  if (st && !lastStart && estado != FALLA) startTorque();
  if (sp && !lastStop) { estado = IDLE; stopAll(); }
  lastStart = st; lastStop = sp;
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_STOP, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);

  // PWM de Timer1 (D9) a ~3.9 kHz en vez de ~490 Hz: menos rizo de corriente
  TCCR1B = (TCCR1B & 0b11111000) | 0x02;

  motorStop();
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

  analogRead(PIN_ACS);  // descarta primera lectura
  calibrateOffset();    // motor apagado
  iFilt = 0;
  Serial.println(F("Listo. Comandos: t k p i n g z o a q f w s x m ?"));
  printParams();
  tLoop = tPrint = millis();
}

// ===================== LOOP =====================
void loop() {
  handleSerial();
  handleButtons();

  uint32_t now = millis();
  if (now - tLoop >= TS_MS) {
    float dt = (now - tLoop) / 1000.0;
    tLoop = now;

    // --- Medicion de corriente (promedio + filtro exponencial) ---
    float iRaw = countsToAmps(readCounts(N_SAMPLES));
    iFilt += EMA_ALPHA * (iRaw - iFilt);

    // --- RPM del encoder ---
    noInterrupts(); long ec = encCount; interrupts();
    float rpmRaw = (ec - encLast) / COUNTS_PER_REV / dt * 60.0;
    encLast = ec;
    rpm += 0.2 * (rpmRaw - rpm);

    // --- Proteccion por sobrecorriente sostenida ---
    if (estado == TORQUE || estado == ABIERTO) {
      if (iFilt > I_MAX) {
        if (!overActive) { overActive = true; tOver = now; }
        else if (now - tOver > T_OVERCURRENT_MS) {
          motorStop(); estado = FALLA;
          Serial.println(F("FALLA: sobrecorriente sostenida. Envia 'x' para reiniciar."));
        }
      } else {
        overActive = false;
      }
    }

    // --- Lazo PI de corriente ---
    if (estado == TORQUE) {
      float iObj = tauObj / KT + I_NOLOAD;
      iObj = min(iObj, I_MAX * 0.8);               // nunca pedir mas del 80% del limite
      float e = iObj - iFilt;
      integral += Ki * e * dt;
      integral = constrain(integral, 0.0, (float)PWM_MAX);  // anti-windup
      float u = Kp * e + integral;
      u = constrain(u, 0.0, (float)PWM_MAX);
      motorForward((uint8_t)u);
    } else if (estado == FALLA && pwmOut != 0) {
      motorStop();
    }
  }

  // --- Salida de datos ---
  uint16_t periodo = (outMode == 0 || outMode >= 3) ? PRINT_MS : (outMode == 1 ? 500 : 100);
  if (now - tPrint >= periodo) {
    tPrint = now;
    float tauEst = KT * (iFilt - I_NOLOAD);
    float tObj = (estado == TORQUE) ? tauObj : 0.0;
    if (outMode == 0) {
      // Formato Teleplot (graficas)
      tele(F("corriente"), iFilt, 3);
      tele(F("torque_est"), tauEst, 4);
      tele(F("torque_obj"), tObj, 4);
      tele(F("pwm"), pwmOut, 0);
      tele(F("rpm"), rpm, 1);
    } else if (outMode == 3) {
      // Serial Plotter del Arduino IDE: torque objetivo vs estimado
      Serial.print(F("torque_obj:")); Serial.print(tObj, 4);
      Serial.print(F(",torque_est:")); Serial.println(tauEst, 4);
    } else if (outMode == 4) {
      // Serial Plotter del Arduino IDE: corriente medida
      Serial.print(F("corriente:")); Serial.println(iFilt, 3);
    } else {
      // Una sola linea legible
      if (outMode == 2) Serial.print('\r');
      Serial.print(NOMBRE_ESTADO[estado]);
      Serial.print(F("  I="));        Serial.print(iFilt, 3);
      Serial.print(F(" A  tau_est=")); Serial.print(tauEst, 3);
      Serial.print(F("  tau_obj="));   Serial.print(tObj, 3);
      Serial.print(F("  PWM="));       Serial.print(pwmOut);
      Serial.print(F("  rpm="));       Serial.print(rpm, 1);
      if (outMode == 1) Serial.println();
      else Serial.print(F("      "));   // borra restos de la linea anterior
    }
  }
}
