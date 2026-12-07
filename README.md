# Simulación de fluido en matriz LED — FRDM-MCXA156

Firmware para la placa **FRDM-MCXA156** que representa un volumen de líquido en una matriz LED de 8×8. La orientación y el movimiento se obtienen de un IMU MPU-9250; un potenciómetro modifica el intervalo de actualización de la animación. La telemetría se envía por UART sin bloquear el bucle principal.

## Demostración

[▶ Ver el video de funcionamiento del circuito en Vimeo](https://vimeo.com/1253381879)

## Hardware

- FRDM-MCXA156.
- Módulo IMU MPU-9250, conectado por I²C.
- Matriz de 8×8 basada en MAX7219.
- Potenciómetro conectado a la entrada analógica.
- Para la matriz alimentada a 5 V: traductor de nivel 74AHCT125 en DIN, CLK y CS/LOAD, fuente de 5 V adecuada y tierra común con la FRDM-MCXA156.
- Cables de conexión y cable USB para programación y UART.

> Las señales del microcontrolador son de 3,3 V. En este montaje las líneas hacia el MAX7219 pasan por el 74AHCT125; no conectes una salida de 5 V hacia un GPIO del microcontrolador.

## Conexiones y pines

Los números de la columna **Pin de paquete** corresponden a la numeración indicada en ConfigTools para el encapsulado MCXA156VLL.

| Función | Periférico/señal | Pin del MCU | Pin de paquete | Conexión externa |
|---|---|---:|---:|---|
| Potenciómetro | ADC1_A0 | P2_4 | 26 | Cursor del potenciómetro; extremos a 3,3 V y GND |
| MPU-9250 SDA | LPI2C3_SDA | P3_28 | 51 | SDA del módulo |
| MPU-9250 SCL | LPI2C3_SCL | P3_27 | 52 | SCL del módulo |
| MAX7219 DIN | LPSPI1_SDO (DO/MOSI) | P3_8 | 69 | DIN, a través del 74AHCT125 |
| MAX7219 CLK | LPSPI1_SCK | P3_10 | 67 | CLK, a través del 74AHCT125 |
| MAX7219 CS/LOAD | LPSPI1_PCS0 | P3_11 | 66 | CS/LOAD, a través del 74AHCT125 |
| UART RX | LPUART0_RXD | P0_2 | 78 | RX de la consola UART |
| UART TX | LPUART0_TXD | P0_3 | 79 | TX de la consola UART |

### MPU-9250

Conecta VCC del módulo a 3,3 V y GND a GND. Conecta SDA/SCL a P3_28/P3_27. En el módulo, fija **NCS a 3,3 V** para seleccionar I²C y conecta **AD0 a GND** para usar la dirección habitual `0x68`. El firmware prueba `0x68` y `0x69` mediante WHO_AM_I. Si el módulo ya incorpora resistencias pull-up en SDA/SCL, no agregues otras sin verificar el circuito.

La configuración activa de esta versión es **LPI2C3**. En los metadatos de pines pueden quedar etiquetas anteriores de LPI2C0/P0_16/P0_17; no son la ruta usada por este firmware. `pin_mux.c` configura las señales P3_28 y P3_27 para LPI2C3.

### MAX7219

Conecta las señales del controlador SPI del micro a las entradas del 74AHCT125 y sus salidas a DIN, CLK y CS/LOAD del módulo. Alimenta el MAX7219 desde la fuente de 5 V prevista para la matriz y une la tierra de esa fuente con GND de la placa. El firmware usa SDO como salida de datos; **SDI no se conecta** a la matriz.

En el pin mux actual, SDO y SCK tienen pull-down interno habilitado y PCS0/CS tiene pull-up interno habilitado. La señal CS es activa en bajo.

## Ajustes de ConfigTools

Los archivos generados están en `frdmmcxa156/board/` (`pin_mux.c`, `peripherals.c` y sus encabezados). Para regenerarlos, usa el proyecto de ConfigTools incluido en `cfg_tools/`; los cambios manuales en archivos generados pueden perderse al volver a generar la configuración.

### Pines

- **ADC1_A0:** P2_4, canal A0, entrada analógica.
- **LPI2C3:** modo Controller/Leader, bus de dos pines open-drain, 100 kHz. SDA P3_28 y SCL P3_27 tienen pull-up interno habilitado.
- **LPSPI1:** modo Controller, polling, 500 kHz, 8 bits por trama, CPOL=0, CPHA=0, MSB primero, PCS0 activo en bajo.
- **LPUART0:** RX P0_2 con pull-up; TX P0_3.

### Periféricos e interrupciones

- **ADC1 (LPADC):** conversión de software por el trigger 0 y canal A0. ConfigTools habilita autocalibración, promedio general de 32 conversiones y promedio hardware de 16 conversiones en el comando A0; también habilita la interrupción FIFO0 con prioridad 3. El componente del potenciómetro inicia una conversión por software cada 10 ms y promedia 8 resultados del FIFO antes de publicar un valor de 12 bits (`0–4095`).
- **CTIMER0:** reloj de entrada de 1 MHz tras el prescaler; Match 0 cada 1 ms, con reset del contador al alcanzar el match e interrupción habilitada, prioridad 2. `CTIMER0_TimebaseCB` incrementa el contador de milisegundos usado por el potenciómetro y el IMU.
- **LPI2C3:** transacciones del MPU-9250 no bloqueantes. El firmware toma una muestra de acelerómetro y giroscopio cada 100 ms.
- **LPSPI1:** transferencias por polling para escribir registros del MAX7219; el driver configura decode apagado, ocho filas, brillo inicial bajo y PCS0 activo en bajo.
- **LPUART0:** interrupción para completar la transmisión no bloqueante de telemetría.

## Comportamiento del firmware

1. `BOARD_InitHardware()` inicializa clocks, pines y periféricos generados por ConfigTools.
2. El potenciómetro se muestrea continuamente; su lectura selecciona un intervalo de actualización de la matriz entre **40 y 300 ms**.
3. El MPU-9250 se inicializa y se lee en segundo plano por I²C. El acelerómetro determina la gravedad/orientación y el giroscopio aporta el impulso y la inercia del líquido.
4. El driver del MAX7219 conserva la posición entre cuadros y desplaza LEDs a celdas vecinas para mantener una masa fija de líquido, con una pequeña ondulación superficial.
5. La UART transmite periódicamente los valores X/Y/Z, el ADC, el intervalo de matriz y el estado SPI. El firmware imprime valores IMU crudos; la referencia fija de orientación usada por la animación está en `frdmmcxa156/board/max7219.c` (`MAX7219_REFERENCE_ACCEL_X/Y`). Ajusta esas constantes si cambia la posición física de montaje.

## Consola serial

Conecta el puerto **MCU-Link VCOM** y abre un monitor serial con:

- Velocidad: **115200 baudios**
- Datos: **8 bits**
- Paridad: **ninguna**
- Parada: **1 bit**
- Control de flujo: **desactivado**
- Final de línea de transmisión: **CRLF** (si el monitor requiere una selección)

La aplicación envía la telemetría por `LPUART0` de forma no bloqueante. La ruta RX está configurada en el pin mux, pero esta versión no procesa comandos entrantes.

## Compilar y cargar

El proyecto usa CMake y los presets `debug` y `release` definidos en `CMakePresets.json`, con el SDK MCUXpresso instalado y la variable `SdkRootDirPath` disponible para la configuración.

En VS Code con la extensión MCUXpresso:

1. Abre la carpeta raíz de este repositorio.
2. Selecciona el preset de configuración **debug** o **release**.
3. Compila el proyecto y carga el firmware a la FRDM-MCXA156 mediante MCU-Link.
4. Abre la consola serial con los parámetros de arriba.

## Archivos principales

- `led_blinky.c`: ciclo principal, tiempo base, lectura de componentes y telemetría UART.
- `frdmmcxa156/board/potentiometer.c/.h`: lectura ADC no bloqueante y promedio del potenciómetro.
- `frdmmcxa156/board/imu.c/.h`: detección e inicialización del MPU-9250 y lecturas no bloqueantes I²C.
- `frdmmcxa156/board/max7219.c/.h`: inicialización del MAX7219 y simulación del fluido mediante LPSPI1.
- `frdmmcxa156/board/pin_mux.c/.h`: rutas y configuración eléctrica de pines.
- `frdmmcxa156/board/peripherals.c/.h`: configuración generada de ADC1, CTIMER0, LPI2C3 y LPSPI1.
- `frdmmcxa156/board_files.cmake`: integra los componentes de `board/` en la compilación.

## Solución de problemas

- **No hay lecturas del IMU:** confirma alimentación de 3,3 V, tierra común, NCS alto, AD0 conectado según la dirección, y SDA/SCL en P3_28/P3_27 (LPI2C3).
- **La matriz no enciende o muestra datos erráticos:** confirma GND común, fuente de 5 V, DIN/CLK/CS en las señales correctas y el sentido del 74AHCT125. Verifica también que LPSPI1 esté en modo 0 y PCS0 activo en bajo.
- **El monitor serial no muestra datos:** selecciona el puerto MCU-Link VCOM correcto y usa 115200, 8-N-1, sin control de flujo.
- **El cero de inclinación no coincide con la posición nivelada:** mide las lecturas X/Y del IMU con el montaje nivelado y actualiza `MAX7219_REFERENCE_ACCEL_X` y `MAX7219_REFERENCE_ACCEL_Y` en `max7219.c`.
