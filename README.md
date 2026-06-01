# ESP32 Training Control - FreeRTOS Dual Core

Proyecto de entrenamiento y control para ESP32-WROOM-32S usando ESP-IDF v5.x, FreeRTOS, tareas fijadas por núcleo, colas, mutex, ADC, I2C, SPI, PWM LEDC, UART CLI y control AC sincronizado por cruce por cero.

## 1. Descripción general

Este firmware implementa una arquitectura concurrente sobre ESP32 utilizando las dos CPUs disponibles mediante FreeRTOS.

El sistema incluye:

- Lectura de sensores analógicos mediante MUX.
- Selección de ganancias de amplificador operacional mediante MUX.
- Normalización de lecturas analógicas usando tabla de ganancias.
- Lectura simulada de sensores digitales por I2C y SPI.
- Control PID / ON-OFF.
- Control DC mediante PWM por periférico LEDC.
- Control AC sincronizado con cruce por cero.
- Interfaz UART CLI no bloqueante para configuración en tiempo real.
- Comunicación entre tareas mediante FreeRTOS Queues.
- Protección de recursos compartidos mediante Mutex.

---

## 2. Arquitectura de tareas

El firmware implementa mínimo cinco tareas FreeRTOS:

| Tarea | Core | Prioridad | Función |
|---|---:|---:|---|
| `Task_Sensors` | Core 0 | 5 | Lee ADC, MUX sensores, sensores I2C/SPI simulados y aplica media móvil |
| `Task_Control_PID` | Core 1 | 6 | Ejecuta control PID u ON-OFF |
| `Task_Actuators` | Core 1 | 5 | Controla PWM DC y actualiza salida AC |
| `Task_Menu_HMI` | Core 0 | 4 | CLI UART no bloqueante |
| `Task_ZeroCross_ISR_Handler` | Core 0 | 10 | Atiende notificación desde ISR de cruce por cero |

---

## 3. Pinout usado

### MUX Amplificador Operacional

| Señal | GPIO |
|---|---:|
| `MUTEX_OP_AMP_S0` | 14 |
| `MUTEX_OP_AMP_S1` | 12 |
| `MUTEX_OP_AMP_S2` | 13 |

### MUX Sensores

| Señal | GPIO |
|---|---:|
| `MUTEX_SENSOR_S0` | 25 |
| `MUTEX_SENSOR_S1` | 26 |
| `MUTEX_SENSOR_S2` | 27 |

### Entradas

| Señal | GPIO |
|---|---:|
| `ANALOG_READ_IN` | 34 |
| `DIGITAL_READ_IN` | 35 |
| `GPIO_39_ADC` | 39 |
| `AD620_IN` | 36 |

### Comunicaciones

| Bus | Señal | GPIO |
|---|---|---:|
| SPI | CLK | 5 |
| SPI | MOSI | 18 |
| SPI | MISO | 19 |
| I2C | SDA | 21 |
| I2C | SCL | 22 |

### Control de potencia

| Señal | GPIO |
|---|---:|
| `ZERO_CROSS_DETECTION` | 2 |
| `CONTROL_AC` | 4 |
| `CONTROL_DC` | 23 |

---

## 4. Tabla de ganancias del amplificador operacional

La ganancia teórica se calcula mediante:

```txt
Av = 1 + RF / RL
```

Donde:

```txt
RL = 1 kΩ
```

| Canal | Resistencia | Ganancia |
|---|---|---:|
| A0 | Trimmer 100K | 1.0x a 101.0x |
| A1 | 1K | 2.0x |
| A2 | 4.7K | 5.7x |
| A3 | 10K | 11.0x |
| A4 | 33K | 34.0x |
| A5 | 47K | 48.0x |
| A6 | 68K | 69.0x |
| A7 | 100K | 101.0x |

El canal A0 se inicializa en `101.0x`, pero puede ajustarse desde la CLI con:

```txt
a0gain 50.0
```

---

## 5. Requisitos

- ESP32-WROOM-32S.
- ESP-IDF v5.x.
- Python configurado por ESP-IDF.
- Cable USB para flasheo y monitor serial.

Verificar instalación:

```bash
idf.py --version
```

---

## 6. Estructura del proyecto

```txt
esp32_training_control/
├── .gitignore
├── README.md
├── CMakeLists.txt
└── main/
    ├── CMakeLists.txt
    └── main.c
```

---

## 7. Compilación

### 7.1 Cargar entorno ESP-IDF

Windows PowerShell:

```powershell
C:\Espressif\frameworks\esp-idf-v5.x\export.ps1
```

Linux/macOS:

```bash
. $HOME/esp/esp-idf/export.sh
```

### 7.2 Entrar al proyecto

```bash
cd esp32_training_control
```

### 7.3 Seleccionar target

```bash
idf.py set-target esp32
```

### 7.4 Configuración opcional

```bash
idf.py menuconfig
```

### 7.5 Compilar

```bash
idf.py build
```

---

## 8. Flasheo

### Windows

```bash
idf.py -p COM3 flash
```

Cambiar `COM3` por el puerto real del ESP32.

### Linux/macOS

```bash
idf.py -p /dev/ttyUSB0 flash
```

---

## 9. Monitor serial

```bash
idf.py -p COM3 monitor
```

O en Linux/macOS:

```bash
idf.py -p /dev/ttyUSB0 monitor
```

También se puede flashear y abrir monitor en un solo comando:

```bash
idf.py -p COM3 flash monitor
```

Para salir del monitor serial:

```txt
Ctrl + ]
```

---

## 10. Comandos UART disponibles

La CLI se comunica por UART0 a `115200 baudios`.

| Comando | Descripción |
|---|---|
| `help` | Muestra ayuda |
| `status` | Muestra estado actual |
| `sp 60.0` | Cambia setpoint |
| `mode pid` | Activa control PID |
| `mode onoff` | Activa control ON-OFF |
| `kp 2.5` | Cambia Kp |
| `ki 0.1` | Cambia Ki |
| `kd 0.01` | Cambia Kd |
| `hyst 2.0` | Cambia histéresis ON-OFF |
| `gain 7` | Selecciona canal del MUX de ganancia |
| `a0gain 50.0` | Ajusta ganancia variable del canal A0 |
| `sensor 3` | Selecciona canal del MUX de sensores |

Ejemplo:

```txt
status
sp 70
mode pid
kp 3.0
ki 0.2
kd 0.05
gain 4
```

---

## 11. Diagrama Mermaid

```mermaid
flowchart TD
    START([Inicio app_main])
    START --> INIT[Inicializar Mutex, Queues y Hardware]
    INIT --> TASKS[Crear tareas FreeRTOS]

    subgraph CORE0[Core 0]
        TS[Task_Sensors]
        HMI[Task_Menu_HMI]
        ZC[Task_ZeroCross_ISR_Handler]
    end

    subgraph CORE1[Core 1]
        PID[Task_Control_PID]
        ACT[Task_Actuators]
    end

    TS -->|Queue sensores| PID
    PID -->|Queue control| ACT

    HMI -->|Mutex control_state| PID
    HMI -->|Mutex MUX| TS

    GPIO2[ISR GPIO2 Zero Cross] -->|Task Notify| ZC
    ZC -->|Pulso sincronizado| GPIO4[CONTROL_AC]

    ACT -->|PWM LEDC| GPIO23[CONTROL_DC]
    ACT -->|Actualiza salida AC| ZC
```

---

## 12. Consideraciones importantes

### Control AC

El firmware calcula un retardo después del cruce por cero y genera un pulso en `CONTROL_AC`.

Este enfoque es válido para control de fase con TRIAC u opto-triac de disparo aleatorio.

Si se utiliza un SSR con cruce por cero integrado, puede que el SSR no permita control de fase proporcional, ya que internamente espera el cruce por cero para activar la carga.

### ADC

El código usa una conversión aproximada de ADC raw a voltaje.

Para mediciones reales de precisión, se recomienda implementar calibración ADC usando las APIs de calibración de ESP-IDF.

### I2C y SPI

El firmware inicializa ambos buses, pero las lecturas digitales por I2C/SPI están simuladas.

Para usar sensores reales, reemplazar:

```c
read_i2c_digital_sensor_simulated()
read_spi_digital_sensor_simulated()
```

por transacciones reales con el dispositivo correspondiente.

---

## 13. Limpieza del proyecto

Para limpiar la compilación:

```bash
idf.py clean
```

Para limpiar completamente:

```bash
idf.py fullclean
```

---

## 14. Problemas comunes

### El puerto no aparece

Verifica cable USB, drivers CP210x/CH340 o permisos en Linux.

En Linux puede ser necesario:

```bash
sudo usermod -a -G dialout $USER
```

Luego cerrar sesión y volver a entrar.

### Error de target

Ejecutar nuevamente:

```bash
idf.py set-target esp32
```

### No compila por versión de ESP-IDF

Este proyecto está pensado para ESP-IDF v5.x.

Verifica con:

```bash
idf.py --version
```

---

## 15. Licencia

Proyecto base de entrenamiento. Puede adaptarse libremente según las necesidades del hardware real.
