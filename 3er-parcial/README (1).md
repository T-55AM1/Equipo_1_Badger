# Control de torque por corriente – 3er parcial

**Equipo:** _(nombres)_  
**Materia / Grupo:** _(...)_  
**Fecha:** _(...)_

## 1. Objetivo

En un motor de CD el torque es proporcional a la corriente: **τ = Kt · I**.
Se mide la corriente con un ACS712 y se implementa un lazo PI de corriente
que mantiene el torque objetivo aunque el eje sea frenado.

## 2. Materiales

- Arduino UNO
- Motorreductor JGA25370, 12 V, 170 RPM, con encoder
- Puente H L298N (jumper de ENA retirado)
- Sensor de corriente ACS712-20A (100 mV/A)
- Fuente externa de 12 V (tierra común con el Arduino)
- Botones START/STOP, brazo de radio conocido y masas para calibrar Kt

## 3. Conexiones

| Componente | Arduino UNO |
|---|---|
| L298N ENA | D9 (PWM) |
| L298N IN1 / IN2 | D7 / D8 |
| Encoder A / B | D2 / D3 |
| Botón START / STOP | D4 / D5 |
| ACS712 OUT | A1 |
| ACS712 VCC / GND | 5 V / GND |
| Tierra | GND común (Arduino, L298N, fuente) |

El ACS712 va **en serie** con el motor (entre la salida OUT1 del L298N y el
motor). El motor se alimenta de la fuente de 12 V, nunca del pin de 5 V.

_(Agregar foto o diagrama del circuito.)_

## 4. Calibración del sensor de corriente

1. **Offset:** con el motor detenido se promedian 1000 lecturas del ADC
   (≈ 512 cuentas, ≈ 2.5 V). Valor obtenido: _____ cuentas.
2. **Conversión ADC → mV → A:**

   ```
   mV = (cuentas − offset) · 5000 / 1023
   I  = mV / 100        (100 mV/A para el ACS712-20A)
   ```

3. **Filtro:** promedio de 32 lecturas por ciclo + filtro exponencial
   (α = 0.3), ciclo de control de 10 ms.
4. **Verificación con multímetro** (comando `o<pwm>` y `a`):

   | PWM | I multímetro (A) | I ACS712 (A) |
   |---|---|---|
   | | | |

   Factor de corrección aplicado (`g`): _____

## 5. Cálculo de Kt

### 5.1 Con la hoja de datos

```
Kt ≈ τ_bloqueo / I_bloqueo
```

| Dato | Valor |
|---|---|
| Torque de bloqueo (kg·cm) | 3 – 4 (según fabricante) |
| Torque de bloqueo (N·m) = kg·cm × 0.0980665 | 0.2942 – 0.3923 |
| Corriente de bloqueo (A) | 1.2 |
| Corriente sin carga (A) | ≈ 0.05 |
| **Kt (N·m/A)** | **0.2451** (3 kg·cm) – **0.3265** (4 kg·cm) |

### 5.2 Experimental (masa colgada de un brazo)

τ = m · g · r, con brazo de **r = 0.30 m**. Con el brazo horizontal se
sostiene la masa con PWM en lazo abierto y el comando `q<masa en g>` mide la
corriente promedio durante 2 s y guarda el punto.

| m (kg) | r (m) | τ = m·g·r (N·m) | I (A) |
|---|---|---|---|
| | | | |

Ajuste lineal por mínimos cuadrados (τ = Kt·I + b) calculado dentro del
sketch con el comando `f`. _(Pegar aquí la salida del monitor serial.)_

- **Kt experimental =** _____ N·m/A
- **I0 (corriente sin carga) =** _____ A
- **R² =** _____

### 5.3 Comparación y valor usado

_(Comparar ambos valores, explicar diferencias: fricción, caja reductora,
resolución del sensor, etc. Indicar el Kt final que se cargó en el código.)_

## 6. Control de torque

### 6.1 Esquema

```
τ_obj ──► I_obj = τ_obj/Kt + I0 ──►(+)── e ──► PI ──► PWM ──► L298N ──► motor
                                    ▲ −                                  │
                                    └───────── I_medida (ACS712) ◄───────┘
                                    τ_est = Kt · (I − I0)
```

### 6.2 Ley de control

```
e(k)  = I_obj − I_medida
I(k)  = I(k−1) + Ki · e(k) · dt        (limitada a 0–255: anti-windup)
PWM   = Kp · e(k) + I(k)               (saturado a 0–255)
```

- Periodo del lazo: 10 ms
- Kp = _____ PWM/A, Ki = _____ PWM/(A·s) _(describir cómo se sintonizaron)_

### 6.3 Protecciones

- Corte si la corriente supera **I_MAX = 2.0 A** durante más de 2 s.
- Torque objetivo limitado a TAU_MAX; corriente objetivo ≤ 80 % de I_MAX.
- Botón STOP y comando `x` detienen el motor en cualquier momento.

## 7. Cómo usarlo

1. Cargar `control_torque.ino` (carpeta `control_torque/`) en el Arduino IDE y
   abrir el monitor serial a 115200 baudios.
2. Con el motor detenido, comando `z` para calibrar el offset.
3. Cargar parámetros: `k<Kt>`, `n<I0>`, `g<factor>`.
4. Fijar torque: `t0.10` y arrancar con `s` o botón START.
5. Frenar el eje con la mano y observar que la corriente y el torque se mantienen.

Gráficas con el **Serial Plotter** del Arduino IDE (Herramientas → Serial
Plotter, 115200 baudios; cerrar antes el monitor serial): `m3` muestra
`torque_obj` y `torque_est`, y `m4` muestra `corriente`. Con `m0` el sketch
también puede enviar el formato de Teleplot (`>variable:valor`).

## 8. Resultados

_(Insertar capturas de Teleplot)_

- **Corriente medida (filtrada)**: `capturas/corriente.png`
- **Torque objetivo vs torque estimado**: `capturas/torque_obj_vs_est.png`

Análisis: _(tiempo de establecimiento, error en estado estable, qué pasa al
frenar el eje, limitaciones de la resolución del sensor.)_

## 9. Video de la demostración

_(Enlace de Drive / YouTube)_

## 10. Estructura del repositorio

```
3er-parcial/
├── control_torque/
│   └── control_torque.ino
├── capturas/
└── README.md
```
