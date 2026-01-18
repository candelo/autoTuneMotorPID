/**
 * @file motor_control.h
 * @brief Motor control with encoder feedback, feedforward and PID
 * @author Auto-generated for STM32F411
 */

#ifndef INC_MOTOR_CONTROL_H_
#define INC_MOTOR_CONTROL_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * CONFIGURACION DEL HARDWARE - AJUSTAR SEGUN TU MOTOR
 * ============================================================================ */

// Encoder configuration
#define ENCODER_CPR             780     // Pulsos por revolucion (ya considerando x4 cuadratura)
#define WHEEL_DIAMETER_MM       34.0f   // Diametro de la rueda en mm
#define WHEEL_CIRCUMFERENCE_MM  (3.14159265f * WHEEL_DIAMETER_MM)

// PWM configuration
#define PWM_MAX_VALUE           3199    // Maximo valor del PWM (TIM3 ARR)
#define PWM_FREQUENCY_HZ        30000   // Frecuencia PWM en Hz

// Voltage configuration
#define VOLTAGE_MAX             8.0f    // Voltaje maximo del driver (100% PWM) - LiPo 2S
#define VOLTAGE_MIN             0.0f    // Voltaje minimo

// Control loop frequency
#define CONTROL_LOOP_FREQ_HZ    1000    // Frecuencia del loop de control (1kHz)
#define CONTROL_LOOP_PERIOD_MS  (1000 / CONTROL_LOOP_FREQ_HZ)

// Velocity calculation
#define VELOCITY_SAMPLE_TIME_MS 10      // Tiempo entre muestras de velocidad

/* ============================================================================
 * ESTRUCTURAS
 * ============================================================================ */

/**
 * @brief Estructura del controlador PID
 */
typedef struct {
    float Kp;                   // Ganancia proporcional
    float Ki;                   // Ganancia integral
    float Kd;                   // Ganancia derivativa

    float setpoint;             // Valor deseado (mm/s)
    float error;                // Error actual
    float prev_error;           // Error anterior
    float integral;             // Acumulador integral
    float derivative;           // Termino derivativo

    float output;               // Salida del PID
    float output_min;           // Limite minimo de salida
    float output_max;           // Limite maximo de salida

    float integral_max;         // Anti-windup: limite del integral
    float dt;                   // Periodo de muestreo en segundos

    bool enabled;               // PID habilitado/deshabilitado
} PID_Controller_t;

/**
 * @brief Estructura del modelo feedforward (velocidad -> voltaje)
 */
typedef struct {
    float a;                    // Coeficiente lineal: V = a * vel + b
    float b;                    // Offset (voltaje minimo para mover motor)
    float deadzone;             // Zona muerta del motor (voltaje minimo)
    bool identified;            // Sistema identificado?
} Feedforward_Model_t;

/**
 * @brief Estructura principal del motor
 */
typedef struct {
    // Hardware handles
    TIM_HandleTypeDef *htim_pwm;      // Timer del PWM
    TIM_HandleTypeDef *htim_encoder;  // Timer del encoder
    uint32_t pwm_channel;             // Canal PWM
    GPIO_TypeDef *dir_port;           // Puerto de direccion (GPIOB)
    uint16_t dir_pin1;                // Pin direccion 1 (GPIO_PIN_0)
    uint16_t dir_pin2;                // Pin direccion 2 (GPIO_PIN_1)

    // Encoder readings
    int32_t encoder_count;            // Conteo actual del encoder
    int32_t encoder_count_prev;       // Conteo anterior
    int32_t encoder_delta;            // Diferencia de conteo

    // Velocity (mm/s)
    float velocity_mms;               // Velocidad actual en mm/s
    float velocity_setpoint;          // Velocidad deseada en mm/s
    float velocity_filtered;          // Velocidad filtrada (EMA)
    float velocity_filter_alpha;      // Coeficiente del filtro (0-1)

    // Voltage and PWM
    float voltage_output;             // Voltaje de salida
    uint16_t pwm_value;               // Valor PWM actual

    // Controllers
    PID_Controller_t pid;             // Controlador PID
    Feedforward_Model_t feedforward;  // Modelo feedforward

    // Control mode
    bool use_feedforward;             // Usar feedforward?
    bool use_pid;                     // Usar PID?
    bool motor_enabled;               // Motor habilitado?
    bool manual_mode;                 // Modo manual (ignora control loop)

    // Timing
    uint32_t last_update_tick;        // Ultimo tick de actualizacion
    uint32_t last_velocity_tick;      // Ultimo tick de calculo de velocidad

    // Statistics for tuning
    float velocity_error_sum;         // Suma de errores (para estadisticas)
    uint32_t sample_count;            // Contador de muestras

} Motor_t;

/**
 * @brief Comando recibido por serial
 */
typedef enum {
    CMD_NONE = 0,
    CMD_SET_VOLTAGE,          // Establecer voltaje directamente
    CMD_SET_VELOCITY,         // Establecer velocidad objetivo
    CMD_SET_PWM,              // Establecer PWM directamente
    CMD_SET_PID_KP,           // Establecer Kp
    CMD_SET_PID_KI,           // Establecer Ki
    CMD_SET_PID_KD,           // Establecer Kd
    CMD_SET_FF_A,             // Establecer coef. feedforward A
    CMD_SET_FF_B,             // Establecer coef. feedforward B
    CMD_ENABLE_PID,           // Habilitar/deshabilitar PID
    CMD_ENABLE_FF,            // Habilitar/deshabilitar feedforward
    CMD_ENABLE_MOTOR,         // Habilitar/deshabilitar motor
    CMD_GET_STATUS,           // Obtener estado actual
    CMD_START_STREAM,         // Iniciar streaming de datos
    CMD_STOP_STREAM,          // Detener streaming
    CMD_RESET_ENCODER,        // Resetear encoder
    CMD_IDENTIFY_START,       // Iniciar identificacion
    CMD_IDENTIFY_STOP,        // Detener identificacion
} Command_t;

/* ============================================================================
 * FUNCIONES PUBLICAS
 * ============================================================================ */

// Inicializacion
void Motor_Init(Motor_t *motor, TIM_HandleTypeDef *htim_pwm,
                TIM_HandleTypeDef *htim_encoder,
                uint32_t pwm_channel,
                GPIO_TypeDef *dir_port, uint16_t dir_pin1, uint16_t dir_pin2);

void PID_Init(PID_Controller_t *pid, float Kp, float Ki, float Kd, float dt);
void Feedforward_Init(Feedforward_Model_t *ff, float a, float b);

// Conversion functions
uint16_t Voltage_To_PWM(float voltage);
float PWM_To_Voltage(uint16_t pwm);
float Velocity_To_Voltage(Feedforward_Model_t *ff, float velocity_mms);

// Motor control
void Motor_SetPWM(Motor_t *motor, int16_t pwm_value);
void Motor_SetVoltage(Motor_t *motor, float voltage);
void Motor_SetVelocity(Motor_t *motor, float velocity_mms);
void Motor_Stop(Motor_t *motor);
void Motor_Enable(Motor_t *motor, bool enable);

// Encoder and velocity
void Motor_UpdateEncoder(Motor_t *motor);
void Motor_CalculateVelocity(Motor_t *motor);
float Motor_GetVelocity(Motor_t *motor);
int32_t Motor_GetEncoderCount(Motor_t *motor);
void Motor_ResetEncoder(Motor_t *motor);

// PID control
float PID_Compute(PID_Controller_t *pid, float measurement);
void PID_Reset(PID_Controller_t *pid);
void PID_SetTunings(PID_Controller_t *pid, float Kp, float Ki, float Kd);
void PID_SetLimits(PID_Controller_t *pid, float min, float max);

// Main control loop
void Motor_ControlLoop(Motor_t *motor);

// Serial communication
void Motor_ProcessCommand(Motor_t *motor, uint8_t *buffer, uint16_t len);
void Motor_SendStatus(Motor_t *motor);
void Motor_SendTelemetry(Motor_t *motor);

// Utility
float Constrain_Float(float value, float min, float max);
int16_t Constrain_Int(int16_t value, int16_t min, int16_t max);

#endif /* INC_MOTOR_CONTROL_H_ */
