/**
 * @file motor_control.c
 * @brief Motor control implementation with encoder feedback, feedforward and PID
 */

#include "motor_control.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* ============================================================================
 * VARIABLES PRIVADAS
 * ============================================================================ */

static char tx_buffer[256];  // Buffer para transmision serial
static bool streaming_enabled = false;

/* ============================================================================
 * FUNCIONES DE UTILIDAD
 * ============================================================================ */

float Constrain_Float(float value, float min, float max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

int16_t Constrain_Int(int16_t value, int16_t min, int16_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/* ============================================================================
 * FUNCIONES DE CONVERSION
 * ============================================================================ */

/**
 * @brief Convierte voltaje (0-7V) a valor PWM (0-3199)
 * @param voltage Voltaje deseado (0 a VOLTAGE_MAX)
 * @return Valor PWM correspondiente
 */
uint16_t Voltage_To_PWM(float voltage) {
    // Limitar voltaje al rango valido
    voltage = Constrain_Float(voltage, VOLTAGE_MIN, VOLTAGE_MAX);

    // Convertir: PWM = (V / V_max) * PWM_max
    float pwm_float = (voltage / VOLTAGE_MAX) * (float)PWM_MAX_VALUE;

    return (uint16_t)pwm_float;
}

/**
 * @brief Convierte valor PWM a voltaje
 * @param pwm Valor PWM (0 a PWM_MAX_VALUE)
 * @return Voltaje correspondiente
 */
float PWM_To_Voltage(uint16_t pwm) {
    return ((float)pwm / (float)PWM_MAX_VALUE) * VOLTAGE_MAX;
}

/**
 * @brief Modelo feedforward: convierte velocidad deseada a voltaje
 * @param ff Puntero al modelo feedforward
 * @param velocity_mms Velocidad deseada en mm/s
 * @return Voltaje necesario para alcanzar esa velocidad
 *
 * Modelo lineal: V = a * velocidad + b
 * Donde:
 *   a = pendiente (V/(mm/s))
 *   b = offset (voltaje minimo para vencer friccion estatica)
 */
float Velocity_To_Voltage(Feedforward_Model_t *ff, float velocity_mms) {
    if (!ff->identified) {
        // Si no esta identificado, usar estimacion conservadora
        return 0.0f;
    }

    float velocity_abs = fabsf(velocity_mms);

    // Si velocidad es muy baja, no aplicar voltaje
    if (velocity_abs < 1.0f) {
        return 0.0f;
    }

    // Modelo lineal: V = a * |vel| + b
    float voltage = ff->a * velocity_abs + ff->b;

    // Aplicar zona muerta
    if (voltage < ff->deadzone) {
        voltage = ff->deadzone;
    }

    return Constrain_Float(voltage, 0.0f, VOLTAGE_MAX);
}

/* ============================================================================
 * INICIALIZACION
 * ============================================================================ */

/**
 * @brief Inicializa la estructura del motor
 */
void Motor_Init(Motor_t *motor, TIM_HandleTypeDef *htim_pwm,
                TIM_HandleTypeDef *htim_encoder,
                uint32_t pwm_channel,
                GPIO_TypeDef *dir_port, uint16_t dir_pin1, uint16_t dir_pin2) {

    // Hardware
    motor->htim_pwm = htim_pwm;
    motor->htim_encoder = htim_encoder;
    motor->pwm_channel = pwm_channel;
    motor->dir_port = dir_port;
    motor->dir_pin1 = dir_pin1;
    motor->dir_pin2 = dir_pin2;

    // Encoder
    motor->encoder_count = 0;
    motor->encoder_count_prev = 0;
    motor->encoder_delta = 0;

    // Velocity
    motor->velocity_mms = 0.0f;
    motor->velocity_setpoint = 0.0f;
    motor->velocity_filtered = 0.0f;
    motor->velocity_filter_alpha = 0.2f;  // Filtro suave

    // Output
    motor->voltage_output = 0.0f;
    motor->pwm_value = 0;

    // Control modes
    motor->use_feedforward = true;
    motor->use_pid = true;
    motor->motor_enabled = false;
    motor->manual_mode = false;

    // Timing
    motor->last_update_tick = HAL_GetTick();
    motor->last_velocity_tick = HAL_GetTick();

    // Statistics
    motor->velocity_error_sum = 0.0f;
    motor->sample_count = 0;

    // Inicializar PID con valores por defecto
    PID_Init(&motor->pid, 0.5f, 0.1f, 0.01f, 0.001f);  // dt = 1ms

    // Inicializar feedforward (valores por defecto, necesita identificacion)
    Feedforward_Init(&motor->feedforward, 0.01f, 0.5f);
}

/**
 * @brief Inicializa el controlador PID
 */
void PID_Init(PID_Controller_t *pid, float Kp, float Ki, float Kd, float dt) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->dt = dt;

    pid->setpoint = 0.0f;
    pid->error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;
    pid->output = 0.0f;

    pid->output_min = -VOLTAGE_MAX;
    pid->output_max = VOLTAGE_MAX;
    pid->integral_max = VOLTAGE_MAX * 2.0f;  // Anti-windup

    pid->enabled = true;
}

/**
 * @brief Inicializa el modelo feedforward
 */
void Feedforward_Init(Feedforward_Model_t *ff, float a, float b) {
    ff->a = a;        // Pendiente: V/(mm/s)
    ff->b = b;        // Offset: voltaje minimo
    ff->deadzone = 0.3f;  // Zona muerta tipica
    ff->identified = false;
}

/* ============================================================================
 * CONTROL DE MOTOR
 * ============================================================================ */

/**
 * @brief Establece el valor PWM directamente (con direccion)
 * @param motor Puntero al motor
 * @param pwm_value Valor PWM (-PWM_MAX_VALUE a +PWM_MAX_VALUE)
 *                  Positivo = adelante, Negativo = atras
 *
 * Direccion con PB0/PB1:
 *   Adelante: PB0=1, PB1=0
 *   Atras:    PB0=0, PB1=1
 *   Freno:    PB0=0, PB1=0 (o ambos en 1)
 */
void Motor_SetPWM(Motor_t *motor, int16_t pwm_value) {
    if (!motor->motor_enabled) {
        __HAL_TIM_SET_COMPARE(motor->htim_pwm, motor->pwm_channel, 0);
        HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin2, GPIO_PIN_RESET);
        motor->pwm_value = 0;
        return;
    }

    // Limitar valor
    pwm_value = Constrain_Int(pwm_value, -PWM_MAX_VALUE, PWM_MAX_VALUE);

    if (pwm_value >= 0) {
        // Direccion adelante: DIR1=1, DIR2=0
        HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->htim_pwm, motor->pwm_channel, (uint16_t)pwm_value);
    } else {
        // Direccion atras: DIR1=0, DIR2=1
        HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin2, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(motor->htim_pwm, motor->pwm_channel, (uint16_t)(-pwm_value));
    }

    motor->pwm_value = (uint16_t)abs(pwm_value);
}

/**
 * @brief Establece el voltaje del motor (con direccion)
 * @param motor Puntero al motor
 * @param voltage Voltaje (-VOLTAGE_MAX a +VOLTAGE_MAX)
 */
void Motor_SetVoltage(Motor_t *motor, float voltage) {
    motor->voltage_output = voltage;

    // Determinar direccion y magnitud
    int16_t sign = (voltage >= 0) ? 1 : -1;
    float voltage_abs = fabsf(voltage);

    // Convertir a PWM
    uint16_t pwm = Voltage_To_PWM(voltage_abs);

    // Aplicar con direccion
    Motor_SetPWM(motor, sign * (int16_t)pwm);
}

/**
 * @brief Establece la velocidad objetivo del motor
 * @param motor Puntero al motor
 * @param velocity_mms Velocidad deseada en mm/s (puede ser negativa)
 */
void Motor_SetVelocity(Motor_t *motor, float velocity_mms) {
    motor->velocity_setpoint = velocity_mms;
    motor->pid.setpoint = velocity_mms;
}

/**
 * @brief Detiene el motor
 */
void Motor_Stop(Motor_t *motor) {
    motor->velocity_setpoint = 0.0f;
    motor->voltage_output = 0.0f;
    Motor_SetPWM(motor, 0);
}

/**
 * @brief Habilita o deshabilita el motor
 */
void Motor_Enable(Motor_t *motor, bool enable) {
    motor->motor_enabled = enable;
    if (!enable) {
        Motor_Stop(motor);
    }
}

/* ============================================================================
 * ENCODER Y VELOCIDAD
 * ============================================================================ */

/**
 * @brief Actualiza la lectura del encoder
 */
void Motor_UpdateEncoder(Motor_t *motor) {
    motor->encoder_count_prev = motor->encoder_count;
    motor->encoder_count = (int32_t)__HAL_TIM_GET_COUNTER(motor->htim_encoder);
    motor->encoder_delta = motor->encoder_count - motor->encoder_count_prev;

    // Manejar overflow del contador de 32 bits
    if (motor->encoder_delta > 2147483647) {
        motor->encoder_delta -= 4294967295;
    } else if (motor->encoder_delta < -2147483647) {
        motor->encoder_delta += 4294967295;
    }
}

/**
 * @brief Calcula la velocidad actual del motor
 *
 * Formula:
 *   velocidad (mm/s) = (delta_encoder / CPR) * circumferencia * (1000 / dt_ms)
 */
void Motor_CalculateVelocity(Motor_t *motor) {
    uint32_t current_tick = HAL_GetTick();
    uint32_t dt_ms = current_tick - motor->last_velocity_tick;

    if (dt_ms < VELOCITY_SAMPLE_TIME_MS) {
        return;  // No ha pasado suficiente tiempo
    }

    motor->last_velocity_tick = current_tick;

    // Actualizar encoder
    Motor_UpdateEncoder(motor);

    // Calcular velocidad
    // vel = (pulsos / CPR) * circumferencia_mm * (1000ms / dt_ms)
    float revolutions = (float)motor->encoder_delta / (float)ENCODER_CPR;
    float distance_mm = revolutions * WHEEL_CIRCUMFERENCE_MM;
    float velocity_raw = distance_mm * (1000.0f / (float)dt_ms);

    // Filtro EMA (Exponential Moving Average)
    motor->velocity_filtered = motor->velocity_filter_alpha * velocity_raw +
                               (1.0f - motor->velocity_filter_alpha) * motor->velocity_filtered;

    motor->velocity_mms = motor->velocity_filtered;
}

float Motor_GetVelocity(Motor_t *motor) {
    return motor->velocity_mms;
}

int32_t Motor_GetEncoderCount(Motor_t *motor) {
    return motor->encoder_count;
}

void Motor_ResetEncoder(Motor_t *motor) {
    __HAL_TIM_SET_COUNTER(motor->htim_encoder, 0);
    motor->encoder_count = 0;
    motor->encoder_count_prev = 0;
    motor->encoder_delta = 0;
}

/* ============================================================================
 * CONTROLADOR PID
 * ============================================================================ */

/**
 * @brief Calcula la salida del PID
 * @param pid Puntero al controlador PID
 * @param measurement Medicion actual (velocidad actual)
 * @return Salida del controlador (voltaje de correccion)
 */
float PID_Compute(PID_Controller_t *pid, float measurement) {
    if (!pid->enabled) {
        return 0.0f;
    }

    // Calcular error
    pid->error = pid->setpoint - measurement;

    // Termino proporcional
    float p_term = pid->Kp * pid->error;

    // Termino integral con anti-windup mejorado
    float integral_new = pid->integral + pid->error * pid->dt;

    // Anti-windup: no acumular si la salida esta saturada y el error tiene el mismo signo
    float output_unsat = p_term + pid->Ki * integral_new + pid->Kd * pid->derivative;
    bool saturated = (output_unsat > pid->output_max) || (output_unsat < pid->output_min);
    bool same_sign = (pid->error * output_unsat) > 0;

    if (saturated && same_sign) {
        // No acumular integral si saturado en la misma direccion
    } else {
        pid->integral = integral_new;
    }

    // Limitar integral
    pid->integral = Constrain_Float(pid->integral, -pid->integral_max, pid->integral_max);

    // Anti-windup adicional: reducir integral si el error cambia de signo (cruce por cero)
    if ((pid->error * pid->prev_error) < 0) {
        pid->integral *= 0.5f;  // Reducir integral en cruce por cero
    }

    float i_term = pid->Ki * pid->integral;

    // Termino derivativo (sobre la medicion para evitar derivative kick)
    pid->derivative = (pid->error - pid->prev_error) / pid->dt;
    float d_term = pid->Kd * pid->derivative;

    // Salida total
    pid->output = p_term + i_term + d_term;

    // Limitar salida
    pid->output = Constrain_Float(pid->output, pid->output_min, pid->output_max);

    // Guardar error para siguiente iteracion
    pid->prev_error = pid->error;

    return pid->output;
}

void PID_Reset(PID_Controller_t *pid) {
    pid->error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;
    pid->output = 0.0f;
}

void PID_SetTunings(PID_Controller_t *pid, float Kp, float Ki, float Kd) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

void PID_SetLimits(PID_Controller_t *pid, float min, float max) {
    pid->output_min = min;
    pid->output_max = max;
}

/* ============================================================================
 * LOOP DE CONTROL PRINCIPAL
 * ============================================================================ */

/**
 * @brief Loop de control principal - llamar cada 1ms
 */
void Motor_ControlLoop(Motor_t *motor) {
    // Calcular velocidad actual (siempre)
    Motor_CalculateVelocity(motor);

    // En modo manual, no modificar el PWM
    if (motor->manual_mode || !motor->motor_enabled) {
        return;
    }

    float voltage_total = 0.0f;

    // 1. Feedforward: estimacion inicial del voltaje
    if (motor->use_feedforward && motor->feedforward.identified) {
        float velocity_abs = fabsf(motor->velocity_setpoint);
        if (velocity_abs > 1.0f) {
            voltage_total = Velocity_To_Voltage(&motor->feedforward, velocity_abs);
        }
    }

    // 2. PID: correccion basada en el error
    if (motor->use_pid) {
        float pid_correction = PID_Compute(&motor->pid, motor->velocity_mms);
        voltage_total += pid_correction;
    }

    // Frenado activo proporcional
    float vel_error = motor->velocity_mms - motor->velocity_setpoint;
    float brake_limit = 0.0f;

    if (motor->velocity_setpoint >= 0) {
        if (vel_error > 50.0f) {
            // Velocidad muy por encima del setpoint: frenado proporcional
            // Maximo frenado cuando vel_error > 200 mm/s
            float brake_ratio = Constrain_Float(vel_error / 200.0f, 0.0f, 1.0f);
            brake_limit = -VOLTAGE_MAX * 0.3f * brake_ratio;
            voltage_total = Constrain_Float(voltage_total, brake_limit, VOLTAGE_MAX);
        } else if (motor->velocity_setpoint > 0) {
            // Normal: voltaje positivo o cero
            voltage_total = Constrain_Float(voltage_total, 0.0f, VOLTAGE_MAX);
        } else {
            // Setpoint = 0
            if (motor->velocity_mms > 20.0f) {
                voltage_total = Constrain_Float(voltage_total, -VOLTAGE_MAX * 0.2f, 0.0f);
            } else if (motor->velocity_mms < -20.0f) {
                voltage_total = Constrain_Float(voltage_total, 0.0f, VOLTAGE_MAX * 0.2f);
            } else {
                voltage_total = 0.0f;
            }
        }
    } else {
        // Setpoint negativo (direccion reversa)
        if (vel_error < -50.0f) {
            float brake_ratio = Constrain_Float(-vel_error / 200.0f, 0.0f, 1.0f);
            brake_limit = VOLTAGE_MAX * 0.3f * brake_ratio;
            voltage_total = Constrain_Float(voltage_total, -VOLTAGE_MAX, brake_limit);
        } else {
            voltage_total = Constrain_Float(voltage_total, -VOLTAGE_MAX, 0.0f);
        }
    }

    // Aplicar voltaje al motor
    Motor_SetVoltage(motor, voltage_total);

    // Actualizar estadisticas
    motor->velocity_error_sum += fabsf(motor->velocity_setpoint - motor->velocity_mms);
    motor->sample_count++;
}

/* ============================================================================
 * COMUNICACION SERIAL
 * ============================================================================ */

/**
 * @brief Procesa comandos recibidos por serial
 * @param motor Puntero al motor
 * @param buffer Buffer con el comando
 * @param len Longitud del buffer
 *
 * Formato de comandos:
 *   V:3.5      - Establecer voltaje a 3.5V
 *   S:100.0    - Establecer velocidad a 100 mm/s
 *   P:1000     - Establecer PWM a 1000
 *   KP:0.5     - Establecer Kp
 *   KI:0.1     - Establecer Ki
 *   KD:0.01    - Establecer Kd
 *   FA:0.01    - Establecer coef. feedforward A
 *   FB:0.5     - Establecer coef. feedforward B
 *   EP:1       - Habilitar PID (1) o deshabilitar (0)
 *   EF:1       - Habilitar feedforward
 *   EM:1       - Habilitar motor
 *   ST         - Obtener estado
 *   SS:1       - Iniciar streaming (1) o detener (0)
 *   RE         - Reset encoder
 *   FI:1       - Marcar feedforward como identificado
 */
void Motor_ProcessCommand(Motor_t *motor, uint8_t *buffer, uint16_t len) {
    char cmd[32];
    float value;

    // Copiar a buffer local y terminar con null
    uint16_t copy_len = (len < 31) ? len : 31;
    memcpy(cmd, buffer, copy_len);
    cmd[copy_len] = '\0';

    // Remover \r\n si existe
    for (int i = 0; i < copy_len; i++) {
        if (cmd[i] == '\r' || cmd[i] == '\n') {
            cmd[i] = '\0';
            break;
        }
    }

    // Parsear comando
    if (strncmp(cmd, "V:", 2) == 0) {
        // Establecer voltaje (modo manual)
        value = atof(&cmd[2]);
        motor->manual_mode = true;
        motor->use_pid = false;
        motor->use_feedforward = false;
        Motor_SetVoltage(motor, value);
        sprintf(tx_buffer, "OK:V=%.2f\r\n", value);

    } else if (strncmp(cmd, "S:", 2) == 0) {
        // Establecer velocidad (modo automatico)
        value = atof(&cmd[2]);
        motor->manual_mode = false;
        motor->use_pid = true;
        Motor_SetVelocity(motor, value);
        sprintf(tx_buffer, "OK:S=%.2f\r\n", value);

    } else if (strncmp(cmd, "P:", 2) == 0) {
        // Establecer PWM directo (modo manual)
        int pwm_val = atoi(&cmd[2]);
        motor->manual_mode = true;
        motor->use_pid = false;
        motor->use_feedforward = false;
        Motor_SetPWM(motor, (int16_t)pwm_val);
        sprintf(tx_buffer, "OK:P=%d\r\n", pwm_val);

    } else if (strncmp(cmd, "KP:", 3) == 0) {
        value = atof(&cmd[3]);
        motor->pid.Kp = value;
        sprintf(tx_buffer, "OK:KP=%.4f\r\n", value);

    } else if (strncmp(cmd, "KI:", 3) == 0) {
        value = atof(&cmd[3]);
        motor->pid.Ki = value;
        sprintf(tx_buffer, "OK:KI=%.4f\r\n", value);

    } else if (strncmp(cmd, "KD:", 3) == 0) {
        value = atof(&cmd[3]);
        motor->pid.Kd = value;
        sprintf(tx_buffer, "OK:KD=%.4f\r\n", value);

    } else if (strncmp(cmd, "FA:", 3) == 0) {
        value = atof(&cmd[3]);
        motor->feedforward.a = value;
        sprintf(tx_buffer, "OK:FA=%.6f\r\n", value);

    } else if (strncmp(cmd, "FB:", 3) == 0) {
        value = atof(&cmd[3]);
        motor->feedforward.b = value;
        sprintf(tx_buffer, "OK:FB=%.4f\r\n", value);

    } else if (strncmp(cmd, "EP:", 3) == 0) {
        motor->pid.enabled = (cmd[3] == '1');
        motor->use_pid = motor->pid.enabled;
        sprintf(tx_buffer, "OK:EP=%d\r\n", motor->use_pid ? 1 : 0);

    } else if (strncmp(cmd, "EF:", 3) == 0) {
        motor->use_feedforward = (cmd[3] == '1');
        sprintf(tx_buffer, "OK:EF=%d\r\n", motor->use_feedforward ? 1 : 0);

    } else if (strncmp(cmd, "EM:", 3) == 0) {
        Motor_Enable(motor, cmd[3] == '1');
        sprintf(tx_buffer, "OK:EM=%d\r\n", motor->motor_enabled ? 1 : 0);

    } else if (strncmp(cmd, "ST", 2) == 0) {
        Motor_SendStatus(motor);
        return;

    } else if (strncmp(cmd, "SS:", 3) == 0) {
        streaming_enabled = (cmd[3] == '1');
        sprintf(tx_buffer, "OK:SS=%d\r\n", streaming_enabled ? 1 : 0);

    } else if (strncmp(cmd, "RE", 2) == 0) {
        Motor_ResetEncoder(motor);
        PID_Reset(&motor->pid);
        sprintf(tx_buffer, "OK:RE\r\n");

    } else if (strncmp(cmd, "FI:", 3) == 0) {
        motor->feedforward.identified = (cmd[3] == '1');
        sprintf(tx_buffer, "OK:FI=%d\r\n", motor->feedforward.identified ? 1 : 0);

    } else if (strncmp(cmd, "PR", 2) == 0) {
        // Reset PID
        PID_Reset(&motor->pid);
        sprintf(tx_buffer, "OK:PR\r\n");

    } else {
        sprintf(tx_buffer, "ERR:Unknown cmd\r\n");
    }

    CDC_Transmit_FS((uint8_t*)tx_buffer, strlen(tx_buffer));
}

/**
 * @brief Envia el estado completo del motor
 */
void Motor_SendStatus(Motor_t *motor) {
    sprintf(tx_buffer,
        "STATUS:VEL=%.2f,SET=%.2f,VOLT=%.2f,PWM=%u,ENC=%ld,"
        "KP=%.4f,KI=%.4f,KD=%.4f,FA=%.6f,FB=%.4f,"
        "EP=%d,EF=%d,EM=%d,FI=%d\r\n",
        motor->velocity_mms,
        motor->velocity_setpoint,
        motor->voltage_output,
        motor->pwm_value,
        motor->encoder_count,
        motor->pid.Kp,
        motor->pid.Ki,
        motor->pid.Kd,
        motor->feedforward.a,
        motor->feedforward.b,
        motor->use_pid ? 1 : 0,
        motor->use_feedforward ? 1 : 0,
        motor->motor_enabled ? 1 : 0,
        motor->feedforward.identified ? 1 : 0
    );
    CDC_Transmit_FS((uint8_t*)tx_buffer, strlen(tx_buffer));
}

/**
 * @brief Envia telemetria (para streaming)
 * Formato: T:timestamp,velocity,setpoint,voltage,pwm,error\r\n
 */
void Motor_SendTelemetry(Motor_t *motor) {
    if (!streaming_enabled) {
        return;
    }

    float error = motor->velocity_setpoint - motor->velocity_mms;

    sprintf(tx_buffer, "T:%lu,%.2f,%.2f,%.3f,%u,%.2f\r\n",
        HAL_GetTick(),
        motor->velocity_mms,
        motor->velocity_setpoint,
        motor->voltage_output,
        motor->pwm_value,
        error
    );
    CDC_Transmit_FS((uint8_t*)tx_buffer, strlen(tx_buffer));
}

/**
 * @brief Retorna si el streaming esta habilitado
 */
bool Motor_IsStreamingEnabled(void) {
    return streaming_enabled;
}
