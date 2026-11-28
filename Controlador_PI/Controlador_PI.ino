// ==========================================
// DEFINICIÓN DE PINES (Arduino UNO / ATmega328P)
// ==========================================
// Encoder A/B (Pines con interrupción externa)
const int PIN_ENC_A = 2;
const int PIN_ENC_B = 3;

// Puente H L298N
const int PIN_PWM   = 9;  // ENA (Velocidad)
const int PIN_IN1   = 7;  // Sentido de giro 1
const int PIN_IN2   = 8;  // Sentido de giro 2

// Botones y potenciómetro
const int PIN_START = 4;  // Botón de arranque
const int PIN_STOP  = 5;  // Botón de paro
const int PIN_POT   = A0; // Potenciómetro

// Sensores de corriente / protección
const int PIN_ACS712 = A1; // Salida analógica de corriente
const int PIN_LM393  = 6;  // Salida digital comparador / IR

// ==========================================
// VARIABLES DE TIEMPO Y CONTROL
// ==========================================
unsigned long tiempoAnterior = 0;
const unsigned long intervaloMs = 50; // Muestreo cada 50 ms (500 Hz)
float offsetCorriente = 2.79;         // Ajuste de cero del ACS712 (mídelo con el motor apagado)
// Ganancias y variables del Controlador PI
float Kp = 0.8;          // Ganancia Proporcional (reacción inmediata)
float Ki = 3.5;          // Ganancia Integral (elimina el error estacionario)
float integralError = 0.0;
int pwmReferencia = 0;   // Objetivo en escala PWM (0-255)
unsigned long tiempoInicioPerfil = 0;

int perfilActual = 1; // Selecciona del 1 al 9
float setpoint = 0.0; // Referencia p(t)

float p0 = 70.0;
const float RPM_MAX = 170.0;
// Variables del Encoder (Ajusta PPR según tu motor JGA25-370, comúnmente 11 pulsos x reducción)
volatile long pulsosEncoder = 0;
const float PPR = 11.0 * 39.0; // Ejemplo: 11 pulsos * reducción 1:34 = 374 pulsos/vuelta
float rpmReal = 0.0;
int pwmReal = 0;

// Variables del Sensor de Corriente (ACS712-20A)
float corrienteAmperios = 0.0;

void setup() {
  Serial.begin(115200);

  // Configuración básica de pines
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_PWM, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_STOP, INPUT_PULLUP);
  pinMode(PIN_LM393, INPUT);
    // Interrupción para contar pulsos del encoder sin perder ninguno
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), contarPulso, RISING);


  tiempoInicioPerfil = millis();
  Serial.println("Envia un numero del 1 al 9 para seleccionar el perfil:");
}

void loop() {
  // Cambiar de caso desde el Monitor Serie
  if (Serial.available() > 0) {
    int opcion = Serial.parseInt();
    if (opcion >= 1 && opcion <= 9) {
      perfilActual = opcion;
      tiempoInicioPerfil = millis(); // Reinicia el tiempo t = 0
      Serial.print("Perfil seleccionado: ");
      Serial.println(perfilActual);
    }
  }

  // Ciclo de ejecución periódica (100 Hz)
  unsigned long tiempoActual = millis();
  if (tiempoActual - tiempoAnterior >= intervaloMs) {
    tiempoAnterior = tiempoActual;

    // Tiempo transcurrido 't' en segundos
    float t = (tiempoActual - tiempoInicioPerfil) / 1000.0;

    // Estructura vacía para las 9 gráficas
    switch (perfilActual) {
      case 1:
        // 1. Constante
        setpoint = p0;
        break;

      case 2:
        // 2. Rampa lineal
        break;

      case 3:
        // 3. Perfil trapezoidal
        break;

      case 4:
        // 4. Senoidal
        break;

      case 5:
        // 5. Escalonada (onda cuadrada)
        break;

      case 6:
        // 6. Exponencial creciente
        break;

      case 7:
        // 7. Perfil Gaussiano
        break;

      case 8:
        // 8. Diente de sierra
        break;

      case 9:
        // 9. Modulación por ruido blanco
        break;

      //case 'H':
      //  // H. Home
      //  break;

      //case 'X':
      //  // X. Cancelar operacion
      //  break;

      default:
        // Caso por defecto (motor detenido)
        setpoint = 0.0;
        break;
    }
        // 1. Calcular RPM y PWM_REAL a partir del encoder
    noInterrupts();
    long pulsosActuales = pulsosEncoder;
    pulsosEncoder = 0;
    interrupts();

    float dt = intervaloMs / 1000.0; // Tiempo de muestreo en segundos (0.05 s)
    rpmReal = (abs(pulsosActuales) / PPR) * (60.0 / dt);
    pwmReal = constrain((rpmReal / RPM_MAX) * 255.0, 0, 255);

    // 2. Convertir Setpoint (RPM) a PWM_REFERENCIA (0 - 255)
    pwmReferencia = constrain((setpoint / RPM_MAX) * 255.0, 0, 255);

    // 3. CÁLCULO DEL CONTROLADOR PI
    int pwmSalida = 0;
    if (setpoint > 0) {
      digitalWrite(PIN_IN1, HIGH);
      digitalWrite(PIN_IN2, LOW);

      // Error en RPM (también puedes calcularlo directo en unidades PWM)
      float error = setpoint - rpmReal;

      // Acumular integral con límite Anti-Windup
      integralError += error * dt;
      integralError = constrain(integralError, -100.0, 100.0);

      // Ecuación PI: u(t) = Kp * e(t) + Ki * integral
      float controlPI = (Kp * error) + (Ki * integralError);
      pwmSalida = constrain((int)controlPI, 0, 255);
    } else {
      digitalWrite(PIN_IN1, LOW);
      digitalWrite(PIN_IN2, LOW);
      integralError = 0.0; // Reiniciar memoria integral al detenerse
      pwmSalida = 0;
    }

    analogWrite(PIN_PWM, pwmSalida);

    // 4. Leer corriente filtrada del ACS712-20A
    long sumaADC = 0;
    for (int i = 0; i < 10; i++) {
      sumaADC += analogRead(PIN_ACS712);
    }
    float voltajeSensor = (sumaADC / 10.0) * (5.0 / 1023.0);
    corrienteAmperios = ((voltajeSensor - 2.5) / 0.1) - offsetCorriente;

    // 5. Imprimir señales para el Serial Plotter
    Serial.print("PWM_REFERENCIA:");
    Serial.print(pwmReferencia);
    Serial.print("\tCORRIENTE_A:");
    Serial.print(corrienteAmperios);
    Serial.print("\tPWM_REAL:");
    Serial.println(pwmReal);



    //Serial.print("Setpoint:");
    //Serial.println(setpoint);
    //Serial.print("\tPWM");
    //Serial.println(pwmSalida);
  }
}
void contarPulso() {
  if (digitalRead(PIN_ENC_B) == LOW) {
    pulsosEncoder++;
  } else {
    pulsosEncoder--;
  }
}

