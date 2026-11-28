#include <Arduino.h>
#include <math.h>
#include <util/atomic.h>

// ============================================================
// JGA25370 + L298N + ENCODER A/B + ACS712-20A + LM393
// Arduino UNO / ATmega328P
//
// Serial:
// 1 ... 9 Seleccionar perfil de velocidad
// G 90 Preparar posicion de 90 grados
// R 1.570796 Preparar posicion en radianes
// D 00:00:15 Duracion de perfiles HH:MM:SS
// P Mostrar estado y posicion
// H Solicitar busqueda de cero
// X Cancelar / detener
//
// START fisico: ejecutar modo seleccionado.
// STOP fisico: detener y cancelar.
// ============================================================

// ----------------------- PINES -------------------------------
constexpr uint8_t ENA = 9;
constexpr uint8_t IN1 = 7;
constexpr uint8_t IN2 = 8;

constexpr uint8_t ENC_A = 2;
constexpr uint8_t ENC_B = 3;

constexpr uint8_t START_PIN = 4;
constexpr uint8_t STOP_PIN = 5;
constexpr uint8_t IR_PIN = 6;

constexpr uint8_t POT_PIN = A0;
constexpr uint8_t CURRENT_PIN = A1;

// ---------------- CALIBRACION OBLIGATORIA --------------------

// NO es un valor confirmado. Calibrar antes de posicionar.
constexpr float COUNTS_PER_OUTPUT_REV = 200.0f;

// Cambiar a -1 si el signo del encoder esta invertido.
constexpr int8_t ENCODER_SIGN = 1;

// true: OUT = LOW cuando detecta la marca.
// Comprobar con el monitor serie / multimetro.
constexpr bool IR_ACTIVE_LOW = true;

// +1: IN1=HIGH, IN2=LOW.
// -1: IN1=LOW, IN2=HIGH.
// Confirmar el sentido mecanico antes de buscar el cero.
constexpr int8_t HOME_DIRECTION = 1;

// PWM limitado durante puesta en marcha.
constexpr uint8_t HOME_PWM = 105;     // lineas modificadas; valores anteriores 65
constexpr uint8_t PWM_MAX = 200;    // lineas modificadas; valores anteriores 170
constexpr uint8_t PWM_MIN = 75;    // lineas modificadas; valores anteriores 35

// Limite temporal para impedir una busqueda indefinida.
constexpr uint32_t HOME_TIMEOUT_MS = 10000UL;

// ---------------- CONTROL ------------------------------------

constexpr uint32_t CONTROL_MS = 50;
constexpr uint32_t PLOT_MS = 100;
constexpr uint32_t DEBOUNCE_MS = 35;

constexpr float RPM_LIMIT = 120.0f;
constexpr float RPM_FILTER_ALPHA = 0.25f;

// Ganancias iniciales. Requieren ajuste experimental.
constexpr float KP_RPM = 10.0f;
constexpr float KI_RPM = 0.0f;

// Control exterior de posicion: RPM por grado de error.
constexpr float KP_POSITION = 5.0f;
constexpr float POSITION_TOL_DEG = 1.5f;
constexpr float POSITION_MAX_RPM = 170.0f;

// Limite de corriente inicial: verificar contra motor y fuente.
constexpr float ADC_VCC = 5.0f;
constexpr float ACS_V_PER_A = 0.100f;
constexpr float CURRENT_TRIP_A = 2.0f;
constexpr uint32_t OVERCURRENT_MS = 150;

// Detector de ausencia de encoder.
constexpr uint32_t NO_ENCODER_TIMEOUT_MS = 1000;
constexpr uint8_t NO_ENCODER_PWM = 85;

// Duracion inicial de cada perfil: 15 segundos.
uint32_t profileDurationMs = 15000UL;

// ---------------- PERFILES DE VELOCIDAD ---------------------
// Unidades: RPM de referencia.
// Las referencias se limitan a RPM_LIMIT.

constexpr float CONSTANT_RPM = 40.0f;

constexpr float RAMP_START_RPM = 0.0f;
constexpr float RAMP_END_RPM = 80.0f;

constexpr float TRAP_LOW_RPM = 0.0f;
constexpr float TRAP_HIGH_RPM = 80.0f;
constexpr float TRAP_ACCEL_FRACTION = 0.25f;
constexpr float TRAP_DECEL_START = 0.75f;

constexpr float SINE_OFFSET = 45.0f;
constexpr float SINE_AMPLITUDE = 20.0f;
constexpr float SINE_HZ = 0.2f;

constexpr float SQUARE_LOW = 25.0f;
constexpr float SQUARE_HIGH = 65.0f;
constexpr float SQUARE_PERIOD_S = 4.0f;

constexpr float POWER_P0 = 15.0f;
constexpr float POWER_ALPHA = 0.15f;
constexpr float POWER_K = 1.3f;

constexpr float GAUSS_PEAK = 80.0f;
constexpr float GAUSS_CENTER_S = 5.0f;
constexpr float GAUSS_SIGMA_S = 1.7f;

constexpr float SAW_PEAK = 70.0f;
constexpr float SAW_PERIOD_S = 3.0f;

constexpr float NOISE_OFFSET = 45.0f;
constexpr float NOISE_AMPLITUDE = 12.0f;
constexpr uint32_t NOISE_HOLD_MS = 150;

// ---------------- ESTADOS ------------------------------------

enum State : uint8_t {
 HOMING,
 IDLE,
 RUN_PROFILE,
 RUN_POSITION,
 DONE,
 FAULT
};

enum Mode : uint8_t {
 PROFILE_MODE,
 POSITION_MODE
};

State state = HOMING;
Mode mode = PROFILE_MODE;

uint8_t selectedProfile = 1;
uint8_t faultCode = 0;

volatile int32_t encoderCount = 0;

float zeroADC = 512.0f;
float currentA = 0.0f;
float filteredRPM = 0.0f;
float referenceRPM = 0.0f;
float integral = 0.0f;

float amplitudeScale = 1.0f;
float targetDegrees = 0.0f;

int appliedPWM = 0;
int32_t lastCount = 0;

uint32_t stateStartMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastPlotMs = 0;
uint32_t lastEncoderMotionMs = 0;
uint32_t overcurrentStartMs = 0;

bool overcurrentActive = false;
bool zeroEstablished = false;

uint32_t noiseBucket = 0xFFFFFFFFUL;
float noiseValue = 0.0f;

String serialBuffer;

// ---------------- ENCODER ------------------------------------

void encoderISR() {
 // Cuenta flancos ascendentes de A.
 // La resolucion final depende del encoder y su reductora.
 encoderCount += digitalRead(ENC_B) ? -1 : 1;
}

int32_t readEncoder() {
 int32_t n;
 ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
 n = encoderCount;
 }
 return n;
}

void setEncoderZero() {
 ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
 encoderCount = 0;
 }
 lastCount = 0;
 filteredRPM = 0.0f;
}

// ---------------- UTILIDADES ----------------------------------

float clipf(float x, float lo, float hi) {
 if (x < lo) return lo;
 if (x > hi) return hi;
 return x;
}

bool irDetected() {
 const int v = digitalRead(IR_PIN);
 return IR_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
}

float positionDegrees() {
 if (COUNTS_PER_OUTPUT_REV <= 0.0f) return 0.0f;

 return (float)readEncoder() * 360.0f /
 COUNTS_PER_OUTPUT_REV;
}

void motorOff() {
 analogWrite(ENA, 0);
 digitalWrite(IN1, LOW);
 digitalWrite(IN2, LOW);

 appliedPWM = 0;
 referenceRPM = 0.0f;
 integral = 0.0f;
}

void driveMotor(int signedPWM) {
 signedPWM = constrain(signedPWM, -(int)PWM_MAX,
 (int)PWM_MAX);

 if (signedPWM == 0) {
 motorOff();
 return;
 }

 if (signedPWM > 0) {
 digitalWrite(IN1, HIGH);
 digitalWrite(IN2, LOW);
 } else {
 digitalWrite(IN1, LOW);
 digitalWrite(IN2, HIGH);
 }

 int pwm = abs(signedPWM);
 if (pwm < PWM_MIN) pwm = PWM_MIN;

 analogWrite(ENA, pwm);
 appliedPWM = signedPWM;
}

void enterFault(uint8_t code) {
 motorOff();
 faultCode = code;
 state = FAULT;

 Serial.print(F("FALLO: "));
 Serial.println(faultCode);
}

// ---------------- SENSOR DE CORRIENTE ------------------------

void calibrateCurrentZero() {
 // Motor desconectado o detenido durante esta calibracion.
 long sum = 0;

 for (uint8_t i = 0; i < 100; i++) {
 sum += analogRead(CURRENT_PIN);
 delay(3);
 }

 zeroADC = sum / 100.0f;
}

void updateCurrentProtection(uint32_t now) {
 // Promedio corto para reducir ruido del ADC.
 long sum = 0;

 for (uint8_t i = 0; i < 4; i++) {
 sum += analogRead(CURRENT_PIN);
 }

 const float adc = sum / 4.0f;

 currentA = (adc - zeroADC) *
 ADC_VCC / 1023.0f / ACS_V_PER_A;

 if (state != RUN_PROFILE && state != RUN_POSITION) {
 overcurrentActive = false;
 return;
 }

 if (fabsf(currentA) >= CURRENT_TRIP_A) {
 if (!overcurrentActive) {
 overcurrentActive = true;
 overcurrentStartMs = now;
 }

 if (now - overcurrentStartMs >= OVERCURRENT_MS) {
 enterFault(2);
 }
 } else {
 overcurrentActive = false;
 }
}

// ---------------- BUSQUEDA DEL CERO --------------------------

void beginHoming(uint32_t now) {
 motorOff();
 zeroEstablished = false;
 stateStartMs = now;
 state = HOMING;

 Serial.println(F("Buscando marca de cero..."));

 if (irDetected()) {
 // La marca ya esta bajo el sensor.
 setEncoderZero();
 zeroEstablished = true;
 motorOff();
 state = IDLE;
 Serial.println(F("Cero establecido en posicion actual."));
 return;
 }

 driveMotor(HOME_DIRECTION * (int)HOME_PWM);
}

void updateHoming(uint32_t now) {
 if (irDetected()) {
 motorOff();
 setEncoderZero();

 zeroEstablished = true;
 state = IDLE;

 Serial.println(F("HOME OK: posicion = 0 grados."));
 return;
 }

 if (now - stateStartMs >= HOME_TIMEOUT_MS) {
 enterFault(1);
 return;
 }

 // Mantener velocidad baja durante la busqueda.
 driveMotor(HOME_DIRECTION * (int)HOME_PWM);
}

// ---------------- GENERADOR DE PERFILES ----------------------

float profileRPM(uint8_t profile, uint32_t elapsedMs) {
 const float t = elapsedMs * 0.001f;
 const float x = clipf(
 (float)elapsedMs / profileDurationMs, 0.0f, 1.0f
 );

 switch (profile) {
 case 1:
 return CONSTANT_RPM;

 case 2:
 return RAMP_START_RPM +
 (RAMP_END_RPM - RAMP_START_RPM) * x;

 case 3:
 if (x < TRAP_ACCEL_FRACTION) {
 return TRAP_LOW_RPM +
 (TRAP_HIGH_RPM - TRAP_LOW_RPM) *
 x / TRAP_ACCEL_FRACTION;
 }

 if (x < TRAP_DECEL_START) {
 return TRAP_HIGH_RPM;
 }

 return TRAP_HIGH_RPM -
 (TRAP_HIGH_RPM - TRAP_LOW_RPM) *
 (x - TRAP_DECEL_START) /
 (1.0f - TRAP_DECEL_START);

 case 4:
 return SINE_OFFSET + SINE_AMPLITUDE *
 sinf(2.0f * PI * SINE_HZ * t);

 case 5:
 return (fmodf(t, SQUARE_PERIOD_S) <
 SQUARE_PERIOD_S / 2.0f)
 ? SQUARE_LOW : SQUARE_HIGH;

 case 6:
 return POWER_P0 *
 powf(1.0f + POWER_ALPHA * t, POWER_K);

 case 7: {
 const float z = (t - GAUSS_CENTER_S) /
 GAUSS_SIGMA_S;
 return GAUSS_PEAK * expf(-z * z);
 }

 case 8:
 return SAW_PEAK *
 fmodf(t, SAW_PERIOD_S) / SAW_PERIOD_S;

 case 9: {
 const uint32_t bucket = elapsedMs / NOISE_HOLD_MS;

 if (bucket != noiseBucket) {
 noiseBucket = bucket;
 noiseValue = random(-10000L, 10001L) / 10000.0f;
 }

 return NOISE_OFFSET + NOISE_AMPLITUDE * noiseValue;
 }

 default:
 return 0.0f;
 }
}

// ---------------- INICIO DE OPERACIONES ----------------------

void startOperation(uint32_t now) {
 if (!zeroEstablished) {
 Serial.println(F("ERROR: cero no establecido."));
 return;
 }

 if (COUNTS_PER_OUTPUT_REV <= 0.0f) {
 enterFault(3);
 return;
 }

 motorOff();

 lastCount = readEncoder();
 filteredRPM = 0.0f;
 integral = 0.0f;
 lastEncoderMotionMs = now;
 lastControlMs = now;
 stateStartMs = now;
 noiseBucket = 0xFFFFFFFFUL;

 amplitudeScale = clipf(analogRead(POT_PIN) / 1023.0f,
 0.05f, 1.0f);

 if (mode == POSITION_MODE) {
 state = RUN_POSITION;
 Serial.println(F("Iniciando posicionamiento."));
 } else {
 state = RUN_PROFILE;
 Serial.print(F("Iniciando perfil "));
 Serial.println(selectedProfile);
 }
}

// ---------------- CONTROL DE VELOCIDAD -----------------------

// Control PI con salida firmada para permitir ambos sentidos.
// Las ganancias iniciales deben ajustarse experimentalmente.

int calculatePI(float targetRPM, float actualRPM, float dt) {
 const float error = targetRPM - actualRPM;

 const float oldIntegral = integral;
 integral += KI_RPM * error * dt;
 integral = clipf(integral, -(float)PWM_MAX,
 (float)PWM_MAX);

 float output = KP_RPM * error + integral;

 // Anti-windup: evitar acumular integral contra saturacion.
 if (output > PWM_MAX && error > 0) {
 integral = oldIntegral;
 output = KP_RPM * error + integral;
 } else if (output < -PWM_MAX && error < 0) {
 integral = oldIntegral;
 output = KP_RPM * error + integral;
 }

 output = clipf(output, -(float)PWM_MAX,
 (float)PWM_MAX);

 if (fabsf(output) < 1.0f) return 0;

 // Compensar friccion estatica con un PWM minimo.
 if (output > 0 && output < PWM_MIN) output = PWM_MIN;
 if (output < 0 && output > -PWM_MIN) output = -PWM_MIN;

 return (int)output;
}

void updateEncoderSpeed(uint32_t now, float dt) {
 const int32_t count = readEncoder();
 const int32_t delta = count - lastCount;
 lastCount = count;

 const float rawRPM = ENCODER_SIGN * delta * 60.0f /
 (COUNTS_PER_OUTPUT_REV * dt);

 filteredRPM += RPM_FILTER_ALPHA *
 (rawRPM - filteredRPM);

 if (delta != 0) {
 lastEncoderMotionMs = now;
 }
}

// ---------------- ACTUALIZACION DE CONTROL -------------------

void updateControl(uint32_t now) {
 if (now - lastControlMs < CONTROL_MS) return;

 const float dt = (now - lastControlMs) * 0.001f;
 lastControlMs = now;

 if (dt <= 0.0f || COUNTS_PER_OUTPUT_REV <= 0.0f) return;

 updateEncoderSpeed(now, dt);

 if (state != RUN_PROFILE && state != RUN_POSITION) return;

 if (state == RUN_PROFILE) {
 const uint32_t elapsed = now - stateStartMs;

 if (elapsed >= profileDurationMs) {
 motorOff();
 state = DONE;
 Serial.println(F("Perfil terminado."));
 return;
 }

 referenceRPM = profileRPM(selectedProfile, elapsed) *
 amplitudeScale;

 referenceRPM = clipf(referenceRPM, 0.0f, RPM_LIMIT);
 }

 if (state == RUN_POSITION) {
 const float errorDeg = targetDegrees - positionDegrees();

 if (fabsf(errorDeg) <= POSITION_TOL_DEG) {
 motorOff();
 state = DONE;

 Serial.println(F("Posicion alcanzada."));
 return;
 }

 // Lazo exterior: posicion a velocidad solicitada.
 referenceRPM = clipf(KP_POSITION * errorDeg,
 -POSITION_MAX_RPM,
 POSITION_MAX_RPM);
 }

 if (referenceRPM == 0.0f) {
 motorOff();
 return;
 }

 // Detener si hay una orden de movimiento pero no hay
 // pulsos del encoder. Requiere validar PWM de arranque.
 if (abs(appliedPWM) >= NO_ENCODER_PWM &&
 now - lastEncoderMotionMs >= NO_ENCODER_TIMEOUT_MS) {
 enterFault(4);
 return;
 }

 const int output = calculatePI(referenceRPM, filteredRPM, dt);
 driveMotor(output);
}

// ---------------- SERIAL -------------------------------------

bool parseDuration(const String &s, uint32_t &resultMs) {
 // Formato HH:MM:SS
 const int a = s.indexOf(':');
 const int b = s.indexOf(':', a + 1);

 if (a < 1 || b < 0) return false;

 const long hh = s.substring(0, a).toInt();
 const long mm = s.substring(a + 1, b).toInt();
 const long ss = s.substring(b + 1).toInt();

 if (hh < 0 || mm < 0 || mm > 59 ||
 ss < 0 || ss > 59) return false;

 const uint64_t totalSeconds =
 (uint64_t)hh * 3600ULL +
 (uint64_t)mm * 60ULL + (uint64_t)ss;

 // millis() permite duraciones de hasta ~49.7 dias.
 if (totalSeconds == 0 ||
 totalSeconds > 4000000ULL) return false;

 resultMs = (uint32_t)(totalSeconds * 1000ULL);
 return true;
}

void printStatus() {
 Serial.print(F("Estado="));
 Serial.print((int)state);

 Serial.print(F(" Perfil="));
 Serial.print(selectedProfile);

 Serial.print(F(" Posicion_deg="));
 Serial.print(positionDegrees(), 2);

 Serial.print(F(" Ref_RPM="));
 Serial.print(referenceRPM, 2);

 Serial.print(F(" Med_RPM="));
 Serial.print(filteredRPM, 2);

 Serial.print(F(" PWM="));
 Serial.print(appliedPWM);

 Serial.print(F(" Corriente_A="));
 Serial.print(currentA, 2);

 Serial.print(F(" Cero="));
 Serial.println(zeroEstablished ? F("OK") : F("NO"));
}

void processCommand(String cmd, uint32_t now) {
 cmd.trim();
 if (cmd.length() == 0) return;

   // STOP por software (sin borrar fallos activos) parte modificada.---------------------------
  if (cmd.equalsIgnoreCase("X")) {
    motorOff();
    if (state != FAULT) state = IDLE;
    Serial.println(F("Operacion cancelada."));
    return;
  }
   // ------------------------------------------------------------------------------------------

 if (cmd.equalsIgnoreCase("P")) {
 printStatus();
 return;
 }

 if (cmd.equalsIgnoreCase("H")) {
 if (state == RUN_PROFILE || state == RUN_POSITION) {
 motorOff();
 state = IDLE;
 }
 beginHoming(now);
 return;
 }

 if (cmd.charAt(0) == 'D' || cmd.charAt(0) == 'd') {
 uint32_t d;
 String value = cmd.substring(1);
 value.trim();

 if (parseDuration(value, d)) {
 profileDurationMs = d;
 Serial.println(F("Duracion de perfil actualizada."));
 } else {
 Serial.println(F("Formato: D HH:MM:SS"));
 }
 return;
 }

 if (cmd.charAt(0) == 'G' || cmd.charAt(0) == 'g') {
 const float degrees = cmd.substring(1).toFloat();

 if (state == RUN_PROFILE || state == RUN_POSITION ||
 !zeroEstablished) {
 Serial.println(F("Deten el motor y establece cero primero."));
 return;
 }

 if (!isfinite(degrees) || fabsf(degrees) > 36000.0f) {
 Serial.println(F("Angulo fuera de rango."));
 return;
 }

 targetDegrees = degrees;
 mode = POSITION_MODE;
 state = IDLE;

 Serial.print(F("Objetivo grados="));
 Serial.println(targetDegrees, 3);
 return;
 }

 if (cmd.charAt(0) == 'R' || cmd.charAt(0) == 'r') {
 const float radians = cmd.substring(1).toFloat();

 if (state == RUN_PROFILE || state == RUN_POSITION ||
 !zeroEstablished) {
 Serial.println(F("Deten el motor y establece cero primero."));
 return;
 }

 if (!isfinite(radians) || fabsf(radians) > 628.3185f) {
 Serial.println(F("Angulo en radianes fuera de rango."));
 return;
 }

 targetDegrees = radians * 180.0f / PI;
 mode = POSITION_MODE;
 state = IDLE;

 Serial.print(F("Objetivo grados equivalente="));
 Serial.println(targetDegrees, 3);
 return;
 }

 if (cmd.length() == 1 &&
 cmd.charAt(0) >= '1' && cmd.charAt(0) <= '9') {
 if (state == RUN_PROFILE || state == RUN_POSITION) {
 Serial.println(F("Deten primero la operacion actual."));
 return;
 }

 selectedProfile = cmd.charAt(0) - '0';
 mode = PROFILE_MODE;

 Serial.print(F("Perfil seleccionado: "));
 Serial.println(selectedProfile);
 return;
 }

 Serial.println(F("Comando no reconocido. Usa 1-9, G, R, D, P, H o X."));
}

void readSerial(uint32_t now) {
 while (Serial.available() > 0) {
 const char c = (char)Serial.read();

 if (c == '\n' || c == '\r') {
 if (serialBuffer.length() > 0) {
 processCommand(serialBuffer, now);
 serialBuffer = "";
 }
 } else if (serialBuffer.length() < 48) {
 serialBuffer += c;
 } else {
 serialBuffer = "";
 Serial.println(F("Comando demasiado largo."));
 }
 }
}

// ---------------- BOTONES FISICOS ----------------------------

bool buttonPressed(uint8_t pin) {
 static uint8_t lastReadingStart = HIGH;
 static uint8_t lastReadingStop = HIGH;
 static uint8_t stableStart = HIGH;
 static uint8_t stableStop = HIGH;
 static uint32_t changeStartMs = 0;
 static uint32_t changeStopMs = 0;

 uint8_t reading = digitalRead(pin);
 uint8_t &lastReading = (pin == START_PIN)
 ? lastReadingStart : lastReadingStop;
 uint8_t &stable = (pin == START_PIN)
 ? stableStart : stableStop;
 uint32_t &changeMs = (pin == START_PIN)
 ? changeStartMs : changeStopMs;

 if (reading != lastReading) {
 lastReading = reading;
 changeMs = millis();
 }

 if (millis() - changeMs >= DEBOUNCE_MS &&
 reading != stable) {
 stable = reading;
 if (stable == LOW) return true;
 }

 return false;
}

void handleButtons(uint32_t now) {
 // STOP tiene prioridad sobre START.
 if (buttonPressed(STOP_PIN)) {
 motorOff();

 // En caso de fallo, STOP no borra el fallo.
 if (state != FAULT) state = IDLE;

 Serial.println(F("STOP fisico: motor detenido."));
 return;
 }

 if (buttonPressed(START_PIN)) {
 if (state == IDLE || state == DONE) {
 startOperation(now);
 } else if (state == FAULT) {
 Serial.println(F("Fallo activo. Reinicia tras inspeccionar."));
 }
 }
}
// ---------------- TELEMETRIA ---------------------------------
//----------------- Parte modificada ---------------------------
void plotData(uint32_t now) {
  // Solo imprime telemetría mientras el motor está ejecutando un perfil o posición
  if (state != RUN_PROFILE && state != RUN_POSITION) return;

  if (now - lastPlotMs < PLOT_MS) return;
  lastPlotMs = now;

  Serial.print(F("Ref_RPM:"));
  Serial.print(referenceRPM, 2);

  Serial.print(F(",Med_RPM:"));
  Serial.print(filteredRPM, 2);

  Serial.print(F(",PWM:"));
  Serial.print(appliedPWM);

  Serial.print(F(",Corriente_A:"));
  Serial.print(currentA, 2);

  Serial.print(F(",Angulo_deg:"));
  Serial.print(positionDegrees(), 2);

  Serial.print(F(",Sensor_IR:"));
  Serial.println(irDetected() ? 1 : 0);
}
//--------------------------------------------------------------
// ---------------- SETUP / LOOP -------------------------------

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  pinMode(START_PIN, INPUT_PULLUP);
  pinMode(STOP_PIN, INPUT_PULLUP);
  pinMode(IR_PIN, INPUT_PULLUP);

  motorOff();

  attachInterrupt(digitalPinToInterrupt(ENC_A),
                  encoderISR, RISING);

  randomSeed(analogRead(A3));

  Serial.println(F("\nControl de motor: inicializando."));
  Serial.println(F("Calibrando cero del ACS712; motor detenido."));

  calibrateCurrentZero();

  lastCount = readEncoder();
  lastControlMs = millis();
  lastPlotMs = millis();

  // Busca cero al arrancar. Verificar sensor y sentido antes
  // de alimentar el motor por primera vez.
  beginHoming(millis());

  Serial.println(F("Comandos: 1-9, G grados, R radianes,"));
  Serial.println(F("D HH:MM:SS, P estado, H home, X cancelar."));
}
// parte modificada ----------------------------------------------------------------------------------------

void loop() {
  const uint32_t now = millis();

  readSerial(now);
  handleButtons(now);

  if (state == HOMING) {
    updateHoming(now);
  }

  updateCurrentProtection(now);
  updateControl(now); // Se ejecuta siempre para mantener filteredRPM en 0 al estar detenido

  plotData(now);
}
//------------------------------------------------------------------------------------------------------


