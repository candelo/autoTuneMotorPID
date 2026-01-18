# Motor Control System - Feedforward + PID

Sistema de control de velocidad para motor DC con encoder de cuadratura en STM32F411. Incluye identificación automática del sistema, auto-tuning del PID con IA y herramientas de análisis.

## Características

- Control de velocidad con Feedforward + PID
- Identificación automática del modelo motor (relación velocidad-voltaje)
- Auto-tuning del PID con optimización Bayesiana/Genética
- Frenado activo proporcional para desaceleraciones rápidas
- Anti-windup mejorado
- Comunicación USB CDC (puerto serial virtual)
- Scripts Python para calibración y análisis

---

## Hardware

### Microcontrolador
- **MCU:** STM32F411CEU6
- **Clock:** 96 MHz

### Conexiones

| Pin | Función |
|-----|---------|
| PA0 | Encoder Canal A (TIM2_CH1) |
| PA1 | Encoder Canal B (TIM2_CH2) |
| PA6 | PWM Motor (TIM3_CH1, 30kHz) |
| PB0 | Dirección 1 (GPIO) |
| PB1 | Dirección 2 (GPIO) |
| PA11/PA12 | USB D-/D+ |

### Configuración PWM
- **Frecuencia:** 30 kHz
- **Resolución:** 3200 cuentas (0-3199)

---

## Configuración Inicial

Editar parámetros en `Core/Inc/motor_control.h`:

```c
#define ENCODER_CPR             780     // Pulsos por revolución (con cuadratura x4)
#define WHEEL_DIAMETER_MM       34.0f   // Diámetro de rueda en mm
#define VOLTAGE_MAX             8.0f    // Voltaje máximo (ej: LiPo 2S = 8V)
```

---

## Comandos Serial (USB CDC)

### Control del Motor

| Comando | Descripción | Ejemplo |
|---------|-------------|---------|
| `EM:1` / `EM:0` | Habilitar / Deshabilitar motor | `EM:1` |
| `S:xxx` | Setpoint de velocidad (mm/s) | `S:300` |
| `V:x.xx` | Voltaje directo (modo manual) | `V:3.5` |
| `P:xxxx` | PWM directo (modo manual) | `P:1600` |

### Configuración PID

| Comando | Descripción | Ejemplo |
|---------|-------------|---------|
| `KP:x.xxx` | Ganancia proporcional | `KP:0.116` |
| `KI:x.xxx` | Ganancia integral | `KI:0.201` |
| `KD:x.xxxx` | Ganancia derivativa | `KD:0.011` |
| `EP:1` / `EP:0` | Habilitar / Deshabilitar PID | `EP:1` |
| `PR` | Reset PID (limpiar integrador) | `PR` |

### Configuración Feedforward

| Comando | Descripción | Ejemplo |
|---------|-------------|---------|
| `FA:x.xxxxxx` | Coeficiente A (pendiente) | `FA:0.006371` |
| `FB:x.xxxx` | Coeficiente B (offset) | `FB:0.3125` |
| `FI:1` / `FI:0` | Marcar como identificado | `FI:1` |
| `EF:1` / `EF:0` | Habilitar / Deshabilitar FF | `EF:1` |

### Monitoreo

| Comando | Descripción |
|---------|-------------|
| `ST` | Estado completo (velocidad, PWM, PID, etc.) |
| `SS:1` / `SS:0` | Iniciar / Detener streaming de telemetría |
| `RE` | Reset encoder a cero |

### Formato de Respuestas

**Estado (ST):**
```
STATUS:VEL=300.50,SET=300.00,VOLT=2.53,PWM=1010,ENC=12345,KP=0.116,KI=0.201,KD=0.011,FA=0.006371,FB=0.3125,EP=1,EF=1,EM=1,FI=1
```

**Telemetría (SS:1):**
```
T:timestamp,velocidad,setpoint,voltaje,pwm,error
T:12345,300.50,300.00,2.53,1010,0.50
```

---

## Procedimiento de Calibración

### Requisitos

```bash
cd python_tools
pip install -r requirements.txt
```

### Paso 1: Verificar Comunicación

1. Conectar STM32 por USB
2. Identificar puerto COM (Windows) o /dev/ttyACM0 (Linux)
3. Abrir terminal serial y probar:

```
ST          # Ver estado
EM:1        # Habilitar motor
P:1600      # PWM al 50%
ST          # Verificar velocidad
EM:0        # Deshabilitar
```

### Paso 2: Identificación del Sistema

Encuentra la relación **V = a × velocidad + b**

```bash
python motor_identification.py --port COM12 --vmin 0.5 --vmax 6.0 --steps 10 --apply
```

**Opciones:**
| Opción | Descripción | Default |
|--------|-------------|---------|
| `--port` | Puerto serial | (requerido) |
| `--vmin` | Voltaje mínimo | 0.5 |
| `--vmax` | Voltaje máximo | 6.0 |
| `--steps` | Pasos de voltaje | 12 |
| `--settle` | Tiempo estabilización (s) | 2.0 |
| `--apply` | Enviar coeficientes al STM32 | No |

**Resultado esperado:**
```
Modelo: V = 0.006371 * velocidad + 0.3125
R^2 = 0.9998

Para aplicar en STM32:
   FA:0.006371
   FB:0.3125
   FI:1
```

### Paso 3: Auto-Tuning del PID

```bash
python pid_autotuner.py --port COM12 --method bayesian --velocity 300 --iterations 25 --apply
```

**Métodos disponibles:**
| Método | Descripción |
|--------|-------------|
| `bayesian` | Optimización Bayesiana (recomendado) |
| `genetic` | Algoritmo genético |
| `ziegler` | Ziegler-Nichols clásico |
| `simplex` | Nelder-Mead |

**Resultado esperado:**
```
Mejor Kp: 0.116174
Mejor Ki: 0.201839
Mejor Kd: 0.011060
Costo final: 20.89
```

### Paso 4: Verificar Respuesta

```bash
python step_response_test.py --port COM12 --steps 0,300,500,100,400,0 --duration 3
```

**Métricas objetivo:**
| Métrica | Valor aceptable |
|---------|-----------------|
| Overshoot | < 15% |
| Undershoot | < 15% |
| Rise time | < 100ms |
| Settling time | < 500ms |
| Error estado estable | < 1% |

### Paso 5: Guardar Configuración

Los valores se guardan automáticamente en `main.c`:

```c
// PID auto-tuned
PID_SetTunings(&motor1.pid, 0.116174f, 0.201839f, 0.01106f);

// Feedforward identificado
motor1.feedforward.a = 0.006371f;
motor1.feedforward.b = 0.3125f;
motor1.feedforward.identified = true;
```

---

## Scripts Python

### motor_identification.py
Identifica el modelo del motor.
```bash
python motor_identification.py --port COM12 --apply
```

### pid_autotuner.py
Auto-tuning del PID.
```bash
python pid_autotuner.py --port COM12 --method bayesian --iterations 25 --apply
```

### step_response_test.py
Test de respuesta a escalones con gráficos.
```bash
python step_response_test.py --port COM12 --steps 0,200,500,100,0 --duration 3
```

### motor_monitor.py
Monitor interactivo con gráficos en tiempo real.
```bash
python motor_monitor.py --port COM12 --plot
```

---

## Arquitectura del Control

```
                 Feedforward
                ┌──────────┐
  Setpoint ────►│ V=a*v+b  │──────┐
    (mm/s)      └──────────┘      │
                                  ▼
                ┌──────────┐   ┌─────┐   ┌───────┐
  Setpoint ────►│   PID    │──►│  +  │──►│ Motor │──► Velocidad
      │         │Controller│   └─────┘   └───────┘
      │         └──────────┘                 │
      │              ▲                       │
      │              │      ┌─────────┐      │
      └──────────────┴──────│ Encoder │◄─────┘
                            └─────────┘
```

---

## Solución de Problemas

| Problema | Solución |
|----------|----------|
| Motor no se mueve | Verificar `EM:1`, probar `P:1600` directo |
| Velocidad incorrecta | Revisar `ENCODER_CPR` y `WHEEL_DIAMETER_MM` |
| Control oscila | Reducir `KI`, re-ejecutar auto-tuning |
| Overshoot alto en frenado | El frenado activo está al 30%, ajustable en código |
| Error conexión serial | Cerrar otros programas, verificar puerto COM |

---

## Estructura del Proyecto

```
ATPIDMOTOR/
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   └── motor_control.h    # Configuración
│   └── Src/
│       ├── main.c             # Loop principal
│       └── motor_control.c    # Control FF+PID
├── python_tools/
│   ├── motor_identification.py
│   ├── pid_autotuner.py
│   ├── step_response_test.py
│   ├── motor_monitor.py
│   └── requirements.txt
└── README.md
```

---

## Ejemplo de Uso Rápido

```bash
# 1. Identificar sistema
python motor_identification.py --port COM12 --apply

# 2. Auto-tune PID
python pid_autotuner.py --port COM12 --method bayesian --apply

# 3. Verificar respuesta
python step_response_test.py --port COM12 --steps 0,300,500,100,0

# 4. Usar el motor
# En terminal serial:
EM:1
S:300    # Ir a 300 mm/s
S:500    # Cambiar a 500 mm/s
S:0      # Detener
EM:0
```

---

## Licencia

Proyecto de código abierto para uso educativo y personal.
