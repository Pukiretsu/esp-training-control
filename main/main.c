/*
 * Proyecto: Módulo de entrenamiento y control ESP32-WROOM-32S
 * Framework: ESP-IDF v5.x
 *
 * Arquitectura:
 * - FreeRTOS con tareas fijadas a Core 0 y Core 1.
 * - Comunicación por Queues.
 * - Protección de recursos compartidos con Mutex.
 * - ISR GPIO2 para cruce por cero.
 * - PWM DC mediante LEDC.
 * - CLI UART no bloqueante por UART0.
 *
 * Compilación:
 *   idf.py set-target esp32
 *   idf.py build
 *   idf.py flash monitor
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/ledc.h"
#include "driver/i2c.h"
#include "driver/spi_master.h"

#include "esp_adc/adc_oneshot.h"

/* ============================================================
 * 1. PINOUT EXACTO SOLICITADO
 * ============================================================ */

/* MUX Amplificador Operacional - Control de Ganancias */
#define MUTEX_OP_AMP_S0 14
#define MUTEX_OP_AMP_S1 12
#define MUTEX_OP_AMP_S2 13

/* MUX Sensores */
#define MUTEX_SENSOR_S0 25
#define MUTEX_SENSOR_S1 26
#define MUTEX_SENSOR_S2 27

/* Entradas de lectura */
#define ANALOG_READ_IN 34
#define DIGITAL_READ_IN 35
#define GPIO_39_ADC 39
#define AD620_IN 36

/* Comunicaciones */
#define SPI_CLK  5
#define SPI_MOSI 18
#define SPI_MISO 19

#define I2C_SDA 21
#define I2C_SCL 22

/* Control de potencia */
#define ZERO_CROSS_DETECTION 2
#define CONTROL_AC 4
#define CONTROL_DC 23

/* ============================================================
 * 2. CONFIGURACIÓN GENERAL
 * ============================================================ */

#define TAG "TRAINING_CTRL"

/* UART CLI */
#define CLI_UART_PORT UART_NUM_0
#define CLI_BAUDRATE 115200
#define CLI_RX_BUF_SIZE 2048
#define CLI_TX_BUF_SIZE 2048
#define CLI_LINE_MAX_LEN 128

/* I2C */
#define I2C_PORT I2C_NUM_0
#define I2C_FREQ_HZ 100000

/* SPI */
#define SPI_HOST_USED SPI2_HOST

/* ADC */
#define ADC_UNIT_USED ADC_UNIT_1
#define ADC_ATTEN_USED ADC_ATTEN_DB_12

/* PWM DC */
#define LEDC_MODE_USED LEDC_HIGH_SPEED_MODE
#define LEDC_TIMER_USED LEDC_TIMER_0
#define LEDC_CHANNEL_USED LEDC_CHANNEL_0
#define LEDC_DUTY_RES LEDC_TIMER_12_BIT
#define LEDC_PWM_FREQ_HZ 5000
#define LEDC_MAX_DUTY ((1U << 12) - 1)

/* AC */
#define AC_MAINS_HZ 60
#define AC_HALF_CYCLE_US (1000000 / (AC_MAINS_HZ * 2))
#define TRIAC_GATE_PULSE_US 100
#define TRIAC_MIN_DELAY_US 200
#define TRIAC_SAFETY_MARGIN_US 300

/* FreeRTOS */
#define TASK_STACK_4K 4096
#define TASK_STACK_6K 6144

#define SENSOR_QUEUE_LEN 4
#define CONTROL_QUEUE_LEN 1

#define MOVING_AVG_WINDOW 8

/* ============================================================
 * 3. MODELOS DE DATOS
 * ============================================================ */

typedef enum {
    CONTROL_MODE_PID = 0,
    CONTROL_MODE_ON_OFF = 1
} control_mode_t;

typedef struct {
    uint8_t channel;
    const char *label;
    float rf_ohms;
    float gain_min;
    float gain_max;
    float gain_selected;
} op_amp_gain_channel_t;

typedef struct {
    float analog_sensor_0_raw;
    float analog_sensor_0_voltage;
    float analog_sensor_0_normalized;

    float analog_sensor_1_raw;
    float analog_sensor_1_voltage;
    float analog_sensor_1_normalized;

    int digital_gpio_35;
    int digital_i2c_simulated;
    int digital_spi_simulated;

    uint8_t sensor_mux_channel;
    uint8_t op_amp_gain_channel;
    float op_amp_gain;

    int64_t timestamp_us;
} sensor_sample_t;

typedef struct {
    float output_percent;
    control_mode_t mode;
    float process_value;
    float setpoint;
    int64_t timestamp_us;
} control_command_t;

typedef struct {
    float setpoint;

    float kp;
    float ki;
    float kd;

    float integral;
    float last_error;
    int64_t last_pid_time_us;

    float output_percent;
    float hysteresis;

    control_mode_t mode;
} control_state_t;

/* ============================================================
 * 4. VARIABLES GLOBALES PROTEGIDAS
 * ============================================================ */

static QueueHandle_t q_sensor_to_pid = NULL;
static QueueHandle_t q_control_to_actuator = NULL;

static SemaphoreHandle_t mutex_op_amp_mux = NULL;
static SemaphoreHandle_t mutex_sensor_mux = NULL;
static SemaphoreHandle_t mutex_i2c_bus = NULL;
static SemaphoreHandle_t mutex_spi_bus = NULL;
static SemaphoreHandle_t mutex_control_state = NULL;
static SemaphoreHandle_t mutex_ac_output = NULL;

static TaskHandle_t task_zero_cross_handle = NULL;

static adc_oneshot_unit_handle_t adc1_handle = NULL;

static volatile float g_ac_output_percent = 0.0f;
static uint8_t g_selected_sensor_mux_channel = 0;
static uint8_t g_selected_op_amp_channel = 7;

/*
 * Ganancias solicitadas.
 *
 * Fórmula usada conceptualmente:
 * Av = 1 + RF / RL
 *
 * RL fija = 1 kΩ.
 *
 * A0 es variable por trimmer 100K:
 * - Ganancia mínima: 1.0x
 * - Ganancia máxima: 101.0x
 * - Se inicializa en 101.0x
 */
static op_amp_gain_channel_t g_gain_table[8] = {
    {0, "A0 Trimmer 100K", 100000.0f, 1.0f,   101.0f, 101.0f},
    {1, "A1 Resistencia 1K",   1000.0f, 2.0f,   2.0f,   2.0f},
    {2, "A2 Resistencia 4.7K", 4700.0f, 5.7f,   5.7f,   5.7f},
    {3, "A3 Resistencia 10K", 10000.0f, 11.0f,  11.0f,  11.0f},
    {4, "A4 Resistencia 33K", 33000.0f, 34.0f,  34.0f,  34.0f},
    {5, "A5 Resistencia 47K", 47000.0f, 48.0f,  48.0f,  48.0f},
    {6, "A6 Resistencia 68K", 68000.0f, 69.0f,  69.0f,  69.0f},
    {7, "A7 Resistencia 100K",100000.0f,101.0f, 101.0f, 101.0f}
};

static control_state_t g_control_state = {
    .setpoint = 50.0f,
    .kp = 2.0f,
    .ki = 0.2f,
    .kd = 0.05f,
    .integral = 0.0f,
    .last_error = 0.0f,
    .last_pid_time_us = 0,
    .output_percent = 0.0f,
    .hysteresis = 2.0f,
    .mode = CONTROL_MODE_PID
};

/* ============================================================
 * 5. UTILIDADES
 * ============================================================ */

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static void cli_print(const char *text)
{
    uart_write_bytes(CLI_UART_PORT, text, strlen(text));
}

static void cli_printf(const char *fmt, ...)
{
    char buffer[256];

    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    uart_write_bytes(CLI_UART_PORT, buffer, strlen(buffer));
}

static adc_channel_t gpio_to_adc1_channel(int gpio)
{
    switch (gpio) {
        case 36: return ADC_CHANNEL_0;
        case 39: return ADC_CHANNEL_3;
        case 34: return ADC_CHANNEL_6;
        case 35: return ADC_CHANNEL_7;
        default: return ADC_CHANNEL_6;
    }
}

static float adc_raw_to_voltage_approx(int raw)
{
    /*
     * Aproximación simple:
     * ADC 12 bits: 0..4095
     * Atenuación 12 dB permite lectura aproximada hasta rango cercano a 3.3V.
     *
     * Para medición real de precisión se recomienda agregar calibración ADC.
     */
    return ((float)raw / 4095.0f) * 3.3f;
}

/* ============================================================
 * 6. CONTROL DE MULTIPLEXORES
 * ============================================================ */

static void write_mux_bits(uint8_t channel, int pin_s0, int pin_s1, int pin_s2)
{
    gpio_set_level(pin_s0, (channel >> 0) & 0x01);
    gpio_set_level(pin_s1, (channel >> 1) & 0x01);
    gpio_set_level(pin_s2, (channel >> 2) & 0x01);
}

/*
 * Selección de canal de ganancia del amplificador operacional.
 * Protegido por mutex para evitar condiciones de carrera en los pines del MUX.
 */
static esp_err_t set_op_amp_gain_channel(uint8_t channel)
{
    if (channel > 7) {
        return ESP_ERR_INVALID_ARG;
    }

    if (xSemaphoreTake(mutex_op_amp_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        write_mux_bits(channel, MUTEX_OP_AMP_S0, MUTEX_OP_AMP_S1, MUTEX_OP_AMP_S2);
        g_selected_op_amp_channel = channel;

        /*
         * Pequeño tiempo de asentamiento analógico del MUX/op-amp.
         * Ajustar según hardware real.
         */
        vTaskDelay(pdMS_TO_TICKS(2));

        xSemaphoreGive(mutex_op_amp_mux);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

/*
 * Selección de canal del MUX de sensores.
 * Protegido por mutex independiente porque son líneas físicas separadas.
 */
static esp_err_t set_sensor_channel(uint8_t channel)
{
    if (channel > 7) {
        return ESP_ERR_INVALID_ARG;
    }

    if (xSemaphoreTake(mutex_sensor_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        write_mux_bits(channel, MUTEX_SENSOR_S0, MUTEX_SENSOR_S1, MUTEX_SENSOR_S2);
        g_selected_sensor_mux_channel = channel;

        vTaskDelay(pdMS_TO_TICKS(2));

        xSemaphoreGive(mutex_sensor_mux);
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

static float get_current_op_amp_gain(void)
{
    uint8_t ch = g_selected_op_amp_channel;
    if (ch > 7) {
        ch = 7;
    }

    return g_gain_table[ch].gain_selected;
}

/* ============================================================
 * 7. MEDIA MÓVIL
 * ============================================================ */

typedef struct {
    float buffer[MOVING_AVG_WINDOW];
    uint8_t index;
    uint8_t count;
    float sum;
} moving_avg_t;

static void moving_avg_init(moving_avg_t *avg)
{
    memset(avg, 0, sizeof(*avg));
}

static float moving_avg_update(moving_avg_t *avg, float sample)
{
    if (avg->count < MOVING_AVG_WINDOW) {
        avg->buffer[avg->index] = sample;
        avg->sum += sample;
        avg->count++;
    } else {
        avg->sum -= avg->buffer[avg->index];
        avg->buffer[avg->index] = sample;
        avg->sum += sample;
    }

    avg->index = (avg->index + 1) % MOVING_AVG_WINDOW;

    return avg->sum / (float)avg->count;
}

/* ============================================================
 * 8. LECTURAS ANALÓGICAS Y DIGITALES SIMULADAS
 * ============================================================ */

static int read_adc_raw_gpio(int gpio)
{
    int raw = 0;
    adc_channel_t channel = gpio_to_adc1_channel(gpio);

    esp_err_t err = adc_oneshot_read(adc1_handle, channel, &raw);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Error ADC GPIO %d: %s", gpio, esp_err_to_name(err));
        return 0;
    }

    return raw;
}

static int read_i2c_digital_sensor_simulated(void)
{
    /*
     * Se inicializa el bus I2C real, pero esta función simula un sensor digital.
     * Aquí podrías reemplazar por una transacción real i2c_master_write_read_device().
     */
    int value = 0;

    if (xSemaphoreTake(mutex_i2c_bus, pdMS_TO_TICKS(20)) == pdTRUE) {
        int64_t t = esp_timer_get_time() / 1000000;
        value = (t % 2) ? 1 : 0;

        xSemaphoreGive(mutex_i2c_bus);
    }

    return value;
}

static int read_spi_digital_sensor_simulated(void)
{
    /*
     * Se inicializa el bus SPI real, pero esta función simula un sensor digital.
     * Aquí podrías agregar un spi_device_handle_t y usar spi_device_transmit().
     */
    int value = 0;

    if (xSemaphoreTake(mutex_spi_bus, pdMS_TO_TICKS(20)) == pdTRUE) {
        int64_t t = esp_timer_get_time() / 500000;
        value = (t % 2) ? 1 : 0;

        xSemaphoreGive(mutex_spi_bus);
    }

    return value;
}

/* ============================================================
 * 9. ISR DE CRUCE POR CERO
 * ============================================================ */

static void IRAM_ATTR zero_cross_isr(void *arg)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if (task_zero_cross_handle != NULL) {
        vTaskNotifyGiveFromISR(task_zero_cross_handle, &higher_priority_task_woken);
    }

    if (higher_priority_task_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/* ============================================================
 * 10. TAREAS FREERTOS
 * ============================================================ */

/*
 * Task_Sensors
 * Core sugerido: Core 0
 *
 * - Lee 2 sensores analógicos a través del MUX de sensores.
 * - Escala la lectura según la ganancia seleccionada en el MUX del op-amp.
 * - Lee 2 sensores digitales simulados: uno por I2C y otro por SPI.
 * - Aplica media móvil.
 * - Envía datos por queue hacia PID.
 */
static void Task_Sensors(void *pvParameters)
{
    moving_avg_t avg_sensor_0;
    moving_avg_t avg_sensor_1;

    moving_avg_init(&avg_sensor_0);
    moving_avg_init(&avg_sensor_1);

    while (true) {
        sensor_sample_t sample = {0};

        uint8_t gain_ch = g_selected_op_amp_channel;
        float gain = get_current_op_amp_gain();

        set_op_amp_gain_channel(gain_ch);

        /* Sensor analógico 0 en canal MUX 0 */
        set_sensor_channel(0);
        int raw0 = read_adc_raw_gpio(ANALOG_READ_IN);
        float voltage0 = adc_raw_to_voltage_approx(raw0);
        float normalized0 = voltage0 / gain;
        normalized0 = moving_avg_update(&avg_sensor_0, normalized0);

        /* Sensor analógico 1 en canal MUX 1 */
        set_sensor_channel(1);
        int raw1 = read_adc_raw_gpio(ANALOG_READ_IN);
        float voltage1 = adc_raw_to_voltage_approx(raw1);
        float normalized1 = voltage1 / gain;
        normalized1 = moving_avg_update(&avg_sensor_1, normalized1);

        sample.analog_sensor_0_raw = raw0;
        sample.analog_sensor_0_voltage = voltage0;
        sample.analog_sensor_0_normalized = normalized0;

        sample.analog_sensor_1_raw = raw1;
        sample.analog_sensor_1_voltage = voltage1;
        sample.analog_sensor_1_normalized = normalized1;

        sample.digital_gpio_35 = gpio_get_level(DIGITAL_READ_IN);
        sample.digital_i2c_simulated = read_i2c_digital_sensor_simulated();
        sample.digital_spi_simulated = read_spi_digital_sensor_simulated();

        sample.sensor_mux_channel = g_selected_sensor_mux_channel;
        sample.op_amp_gain_channel = gain_ch;
        sample.op_amp_gain = gain;

        sample.timestamp_us = esp_timer_get_time();

        if (xQueueSend(q_sensor_to_pid, &sample, pdMS_TO_TICKS(10)) != pdTRUE) {
            ESP_LOGW(TAG, "Queue sensores llena, muestra descartada");
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/*
 * Task_Control_PID
 * Core sugerido: Core 1
 *
 * - Recibe datos de sensores.
 * - Ejecuta PID con anti-windup.
 * - Permite modo ON-OFF.
 * - Publica salida 0..100%.
 */
static void Task_Control_PID(void *pvParameters)
{
    sensor_sample_t sensor;
    control_command_t cmd;

    while (true) {
        if (xQueueReceive(q_sensor_to_pid, &sensor, portMAX_DELAY) == pdTRUE) {
            float process_value = sensor.analog_sensor_0_normalized * 100.0f;
            process_value = clamp_float(process_value, 0.0f, 100.0f);

            if (xSemaphoreTake(mutex_control_state, pdMS_TO_TICKS(50)) == pdTRUE) {
                int64_t now_us = esp_timer_get_time();

                float dt = 0.1f;
                if (g_control_state.last_pid_time_us > 0) {
                    dt = (float)(now_us - g_control_state.last_pid_time_us) / 1000000.0f;
                    dt = clamp_float(dt, 0.001f, 1.0f);
                }

                g_control_state.last_pid_time_us = now_us;

                float output = g_control_state.output_percent;
                float error = g_control_state.setpoint - process_value;

                if (g_control_state.mode == CONTROL_MODE_PID) {
                    float derivative = (error - g_control_state.last_error) / dt;

                    /*
                     * Anti-windup:
                     * - Se integra con límites.
                     * - El término integral se limita para evitar acumulación excesiva.
                     */
                    g_control_state.integral += error * dt;
                    g_control_state.integral = clamp_float(g_control_state.integral, -100.0f, 100.0f);

                    output =
                        (g_control_state.kp * error) +
                        (g_control_state.ki * g_control_state.integral) +
                        (g_control_state.kd * derivative);

                    output = clamp_float(output, 0.0f, 100.0f);
                    g_control_state.last_error = error;
                } else {
                    /*
                     * Control ON-OFF con histéresis.
                     */
                    if (process_value < (g_control_state.setpoint - g_control_state.hysteresis)) {
                        output = 100.0f;
                    } else if (process_value > (g_control_state.setpoint + g_control_state.hysteresis)) {
                        output = 0.0f;
                    }
                }

                g_control_state.output_percent = output;

                cmd.output_percent = output;
                cmd.mode = g_control_state.mode;
                cmd.process_value = process_value;
                cmd.setpoint = g_control_state.setpoint;
                cmd.timestamp_us = now_us;

                xSemaphoreGive(mutex_control_state);

                xQueueOverwrite(q_control_to_actuator, &cmd);
            }
        }
    }
}

/*
 * Task_Actuators
 * Core sugerido: Core 1
 *
 * - Recibe salida de control.
 * - Ajusta PWM DC por LEDC.
 * - Actualiza porcentaje usado por la tarea de cruce por cero AC.
 */
static void Task_Actuators(void *pvParameters)
{
    control_command_t cmd;

    while (true) {
        if (xQueueReceive(q_control_to_actuator, &cmd, portMAX_DELAY) == pdTRUE) {
            float output = clamp_float(cmd.output_percent, 0.0f, 100.0f);

            uint32_t duty = (uint32_t)((output / 100.0f) * LEDC_MAX_DUTY);

            ledc_set_duty(LEDC_MODE_USED, LEDC_CHANNEL_USED, duty);
            ledc_update_duty(LEDC_MODE_USED, LEDC_CHANNEL_USED);

            if (xSemaphoreTake(mutex_ac_output, pdMS_TO_TICKS(20)) == pdTRUE) {
                g_ac_output_percent = output;
                xSemaphoreGive(mutex_ac_output);
            }

            ESP_LOGI(TAG,
                     "Actuadores -> Salida: %.2f%% | PV: %.2f | SP: %.2f | Modo: %s",
                     output,
                     cmd.process_value,
                     cmd.setpoint,
                     cmd.mode == CONTROL_MODE_PID ? "PID" : "ON-OFF");
        }
    }
}

/*
 * Task_ZeroCross_ISR_Handler
 * Core sugerido: Core 0
 * Prioridad alta.
 *
 * - Espera notificación directa desde ISR GPIO2.
 * - Calcula retardo de disparo del TRIAC.
 * - Genera pulso en GPIO4.
 */
static void Task_ZeroCross_ISR_Handler(void *pvParameters)
{
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        float output = 0.0f;

        if (xSemaphoreTake(mutex_ac_output, 0) == pdTRUE) {
            output = g_ac_output_percent;
            xSemaphoreGive(mutex_ac_output);
        }

        output = clamp_float(output, 0.0f, 100.0f);

        if (output <= 0.1f) {
            gpio_set_level(CONTROL_AC, 0);
            continue;
        }

        /*
         * Mapeo:
         * - 100% potencia: disparo casi inmediato.
         * - 1% potencia: disparo cerca del final del semiciclo.
         */
        uint32_t max_delay =
            AC_HALF_CYCLE_US - TRIAC_GATE_PULSE_US - TRIAC_SAFETY_MARGIN_US;

        uint32_t delay_us =
            TRIAC_MIN_DELAY_US +
            (uint32_t)((100.0f - output) / 100.0f *
            (float)(max_delay - TRIAC_MIN_DELAY_US));

        if (delay_us > max_delay) {
            delay_us = max_delay;
        }

        esp_rom_delay_us(delay_us);

        gpio_set_level(CONTROL_AC, 1);
        esp_rom_delay_us(TRIAC_GATE_PULSE_US);
        gpio_set_level(CONTROL_AC, 0);
    }
}

/*
 * Task_Menu_HMI
 * Core sugerido: Core 0
 *
 * CLI UART no bloqueante.
 *
 * Comandos:
 *   help
 *   status
 *   sp 55.0
 *   mode pid
 *   mode onoff
 *   kp 2.5
 *   ki 0.1
 *   kd 0.01
 *   hyst 2.0
 *   gain 7
 *   a0gain 50.0
 *   sensor 3
 */
static void print_help(void)
{
    cli_print("\r\n");
    cli_print("===== MENU ESP32 TRAINING CONTROL =====\r\n");
    cli_print("help              -> Mostrar ayuda\r\n");
    cli_print("status            -> Estado actual\r\n");
    cli_print("sp <valor>        -> Cambiar setpoint. Ej: sp 60.0\r\n");
    cli_print("mode pid          -> Modo PID\r\n");
    cli_print("mode onoff        -> Modo ON-OFF\r\n");
    cli_print("kp <valor>        -> Cambiar Kp\r\n");
    cli_print("ki <valor>        -> Cambiar Ki\r\n");
    cli_print("kd <valor>        -> Cambiar Kd\r\n");
    cli_print("hyst <valor>      -> Histeresis ON-OFF\r\n");
    cli_print("gain <0..7>       -> Canal MUX ganancia op-amp\r\n");
    cli_print("a0gain <1..101>   -> Ganancia variable canal A0\r\n");
    cli_print("sensor <0..7>     -> Canal MUX sensores\r\n");
    cli_print("=======================================\r\n\r\n");
}

static void print_status(void)
{
    if (xSemaphoreTake(mutex_control_state, pdMS_TO_TICKS(50)) == pdTRUE) {
        cli_printf("\r\n--- STATUS ---\r\n");
        cli_printf("Modo: %s\r\n", g_control_state.mode == CONTROL_MODE_PID ? "PID" : "ON-OFF");
        cli_printf("SP: %.2f\r\n", g_control_state.setpoint);
        cli_printf("Kp: %.4f | Ki: %.4f | Kd: %.4f\r\n",
                   g_control_state.kp,
                   g_control_state.ki,
                   g_control_state.kd);
        cli_printf("Histeresis: %.2f\r\n", g_control_state.hysteresis);
        cli_printf("Salida: %.2f%%\r\n", g_control_state.output_percent);
        xSemaphoreGive(mutex_control_state);
    }

    cli_printf("MUX sensor actual: A%d\r\n", g_selected_sensor_mux_channel);
    cli_printf("MUX ganancia actual: A%d | %.2fx | %s\r\n",
               g_selected_op_amp_channel,
               get_current_op_amp_gain(),
               g_gain_table[g_selected_op_amp_channel].label);

    cli_print("Tabla de ganancias:\r\n");
    for (int i = 0; i < 8; i++) {
        cli_printf("  A%d -> %.2fx | %.0f%% | %s\r\n",
                   i,
                   g_gain_table[i].gain_selected,
                   g_gain_table[i].gain_selected * 100.0f,
                   g_gain_table[i].label);
    }

    cli_print("----------------\r\n\r\n");
}

static void process_cli_command(char *line)
{
    char *cmd = strtok(line, " \r\n");
    if (cmd == NULL) {
        return;
    }

    if (strcmp(cmd, "help") == 0) {
        print_help();
    } else if (strcmp(cmd, "status") == 0) {
        print_status();
    } else if (strcmp(cmd, "sp") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            float sp = atof(arg);
            if (xSemaphoreTake(mutex_control_state, pdMS_TO_TICKS(50)) == pdTRUE) {
                g_control_state.setpoint = sp;
                g_control_state.integral = 0.0f;
                xSemaphoreGive(mutex_control_state);
            }
            cli_printf("Setpoint actualizado: %.2f\r\n", sp);
        }
    } else if (strcmp(cmd, "mode") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            if (xSemaphoreTake(mutex_control_state, pdMS_TO_TICKS(50)) == pdTRUE) {
                if (strcmp(arg, "pid") == 0) {
                    g_control_state.mode = CONTROL_MODE_PID;
                    cli_print("Modo actualizado: PID\r\n");
                } else if (strcmp(arg, "onoff") == 0) {
                    g_control_state.mode = CONTROL_MODE_ON_OFF;
                    cli_print("Modo actualizado: ON-OFF\r\n");
                } else {
                    cli_print("Modo invalido. Usa: mode pid | mode onoff\r\n");
                }

                g_control_state.integral = 0.0f;
                g_control_state.last_error = 0.0f;

                xSemaphoreGive(mutex_control_state);
            }
        }
    } else if (strcmp(cmd, "kp") == 0 || strcmp(cmd, "ki") == 0 || strcmp(cmd, "kd") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            float value = atof(arg);

            if (xSemaphoreTake(mutex_control_state, pdMS_TO_TICKS(50)) == pdTRUE) {
                if (strcmp(cmd, "kp") == 0) g_control_state.kp = value;
                if (strcmp(cmd, "ki") == 0) g_control_state.ki = value;
                if (strcmp(cmd, "kd") == 0) g_control_state.kd = value;

                g_control_state.integral = 0.0f;
                xSemaphoreGive(mutex_control_state);
            }

            cli_printf("%s actualizado: %.4f\r\n", cmd, value);
        }
    } else if (strcmp(cmd, "hyst") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            float value = atof(arg);
            value = clamp_float(value, 0.0f, 50.0f);

            if (xSemaphoreTake(mutex_control_state, pdMS_TO_TICKS(50)) == pdTRUE) {
                g_control_state.hysteresis = value;
                xSemaphoreGive(mutex_control_state);
            }

            cli_printf("Histeresis actualizada: %.2f\r\n", value);
        }
    } else if (strcmp(cmd, "gain") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            uint8_t channel = (uint8_t)atoi(arg);

            if (set_op_amp_gain_channel(channel) == ESP_OK) {
                cli_printf("Canal MUX op-amp actualizado: A%d | %.2fx\r\n",
                           channel,
                           get_current_op_amp_gain());
            } else {
                cli_print("Canal invalido. Usa 0..7\r\n");
            }
        }
    } else if (strcmp(cmd, "a0gain") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            float value = atof(arg);
            value = clamp_float(value, 1.0f, 101.0f);

            g_gain_table[0].gain_selected = value;

            cli_printf("Ganancia A0 actualizada: %.2fx | %.0f%%\r\n",
                       value,
                       value * 100.0f);
        }
    } else if (strcmp(cmd, "sensor") == 0) {
        char *arg = strtok(NULL, " \r\n");
        if (arg) {
            uint8_t channel = (uint8_t)atoi(arg);

            if (set_sensor_channel(channel) == ESP_OK) {
                cli_printf("Canal MUX sensores actualizado: A%d\r\n", channel);
            } else {
                cli_print("Canal invalido. Usa 0..7\r\n");
            }
        }
    } else {
        cli_print("Comando no reconocido. Usa 'help'.\r\n");
    }
}

static void Task_Menu_HMI(void *pvParameters)
{
    uint8_t byte;
    char line[CLI_LINE_MAX_LEN];
    size_t line_pos = 0;

    print_help();

    while (true) {
        int len = uart_read_bytes(CLI_UART_PORT, &byte, 1, pdMS_TO_TICKS(20));

        if (len > 0) {
            if (byte == '\r' || byte == '\n') {
                if (line_pos > 0) {
                    line[line_pos] = '\0';
                    cli_print("\r\n");
                    process_cli_command(line);
                    line_pos = 0;
                }
            } else if (byte == 0x08 || byte == 0x7F) {
                if (line_pos > 0) {
                    line_pos--;
                    cli_print("\b \b");
                }
            } else {
                if (line_pos < CLI_LINE_MAX_LEN - 1) {
                    line[line_pos++] = (char)byte;
                    uart_write_bytes(CLI_UART_PORT, (const char *)&byte, 1);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* ============================================================
 * 11. INICIALIZACIÓN DE HARDWARE
 * ============================================================ */

static void init_gpio(void)
{
    gpio_config_t out_conf = {
        .pin_bit_mask =
            (1ULL << MUTEX_OP_AMP_S0) |
            (1ULL << MUTEX_OP_AMP_S1) |
            (1ULL << MUTEX_OP_AMP_S2) |
            (1ULL << MUTEX_SENSOR_S0) |
            (1ULL << MUTEX_SENSOR_S1) |
            (1ULL << MUTEX_SENSOR_S2) |
            (1ULL << CONTROL_AC),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&out_conf));

    gpio_set_level(CONTROL_AC, 0);

    gpio_config_t in_conf = {
        .pin_bit_mask = (1ULL << DIGITAL_READ_IN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&in_conf));

    gpio_config_t zc_conf = {
        .pin_bit_mask = (1ULL << ZERO_CROSS_DETECTION),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };

    ESP_ERROR_CHECK(gpio_config(&zc_conf));
}

static void init_adc(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_USED,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .atten = ADC_ATTEN_USED,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };

    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, gpio_to_adc1_channel(ANALOG_READ_IN), &chan_config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, gpio_to_adc1_channel(DIGITAL_READ_IN), &chan_config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, gpio_to_adc1_channel(GPIO_39_ADC), &chan_config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, gpio_to_adc1_channel(AD620_IN), &chan_config));
}

static void init_uart_cli(void)
{
    uart_config_t uart_config = {
        .baud_rate = CLI_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(uart_driver_install(
        CLI_UART_PORT,
        CLI_RX_BUF_SIZE,
        CLI_TX_BUF_SIZE,
        0,
        NULL,
        0
    ));

    ESP_ERROR_CHECK(uart_param_config(CLI_UART_PORT, &uart_config));

    /*
     * UART0 usa los pines por defecto del conversor USB-Serial.
     */
    ESP_ERROR_CHECK(uart_set_pin(
        CLI_UART_PORT,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    ));
}

static void init_i2c(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
        .clk_flags = 0
    };

    ESP_ERROR_CHECK(i2c_param_config(I2C_PORT, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0));
}

static void init_spi(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = SPI_MOSI,
        .miso_io_num = SPI_MISO,
        .sclk_io_num = SPI_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST_USED, &buscfg, SPI_DMA_CH_AUTO));
}

static void init_ledc_pwm(void)
{
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_MODE_USED,
        .duty_resolution = LEDC_DUTY_RES,
        .timer_num = LEDC_TIMER_USED,
        .freq_hz = LEDC_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t channel_conf = {
        .gpio_num = CONTROL_DC,
        .speed_mode = LEDC_MODE_USED,
        .channel = LEDC_CHANNEL_USED,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_USED,
        .duty = 0,
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&channel_conf));
}

static void init_zero_cross_interrupt(void)
{
    /*
     * El servicio ISR se instala sin ESP_INTR_FLAG_IRAM.
     * Si se requiere IRAM estricta, mantener ISR y dependencias en IRAM.
     */
    esp_err_t err = gpio_install_isr_service(0);

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }

    ESP_ERROR_CHECK(gpio_isr_handler_add(
        ZERO_CROSS_DETECTION,
        zero_cross_isr,
        NULL
    ));
}

static void create_mutexes_and_queues(void)
{
    mutex_op_amp_mux = xSemaphoreCreateMutex();
    mutex_sensor_mux = xSemaphoreCreateMutex();
    mutex_i2c_bus = xSemaphoreCreateMutex();
    mutex_spi_bus = xSemaphoreCreateMutex();
    mutex_control_state = xSemaphoreCreateMutex();
    mutex_ac_output = xSemaphoreCreateMutex();

    configASSERT(mutex_op_amp_mux);
    configASSERT(mutex_sensor_mux);
    configASSERT(mutex_i2c_bus);
    configASSERT(mutex_spi_bus);
    configASSERT(mutex_control_state);
    configASSERT(mutex_ac_output);

    q_sensor_to_pid = xQueueCreate(SENSOR_QUEUE_LEN, sizeof(sensor_sample_t));
    q_control_to_actuator = xQueueCreate(CONTROL_QUEUE_LEN, sizeof(control_command_t));

    configASSERT(q_sensor_to_pid);
    configASSERT(q_control_to_actuator);
}

/* ============================================================
 * 12. APP MAIN
 * ============================================================ */

void app_main(void)
{
    ESP_LOGI(TAG, "Inicializando sistema ESP32 Training Control...");

    create_mutexes_and_queues();

    init_gpio();
    init_uart_cli();
    init_adc();
    init_i2c();
    init_spi();
    init_ledc_pwm();

    set_op_amp_gain_channel(g_selected_op_amp_channel);
    set_sensor_channel(g_selected_sensor_mux_channel);

    /*
     * Tareas distribuidas lógicamente entre Core 0 y Core 1.
     *
     * Core 0:
     * - Sensores
     * - CLI UART
     * - Handler cruce por cero
     *
     * Core 1:
     * - PID
     * - Actuadores
     */
    xTaskCreatePinnedToCore(
        Task_ZeroCross_ISR_Handler,
        "Task_ZeroCross_ISR_Handler",
        TASK_STACK_4K,
        NULL,
        10,
        &task_zero_cross_handle,
        0
    );

    init_zero_cross_interrupt();

    xTaskCreatePinnedToCore(
        Task_Sensors,
        "Task_Sensors",
        TASK_STACK_4K,
        NULL,
        5,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        Task_Menu_HMI,
        "Task_Menu_HMI",
        TASK_STACK_6K,
        NULL,
        4,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        Task_Control_PID,
        "Task_Control_PID",
        TASK_STACK_4K,
        NULL,
        6,
        NULL,
        1
    );

    xTaskCreatePinnedToCore(
        Task_Actuators,
        "Task_Actuators",
        TASK_STACK_4K,
        NULL,
        5,
        NULL,
        1
    );

    ESP_LOGI(TAG, "Sistema iniciado correctamente.");
}
