# Análisis y cambios archivo por archivo

## Archivos modificados

| Archivo | Cambios principales | Riesgo controlado |
|---|---|---|
| `ViVi_Firmware_2_1_Industrial.ino` | Bucle cooperativo, servicio de red y servos en cada iteración, presupuestos Serial/TCP, inicialización segura de cabeceras y frames, comprobación de escrituras. | Bloqueo del watchdog, basura no inicializada y corrupción al instalar movimientos. |
| `System.cpp` | Máquina de estados Wi-Fi no bloqueante, buffers fijos, rutas acotadas, streaming de listados, TCP robusto, flags para editor/OTA. | Fragmentación del heap, esperas de hasta decenas de segundos y endpoints inseguros. |
| `System.h` | Versión 2.1.0, nombre `Cytisus Industrial`, banderas de seguridad y API de servicio. | Configuración dispersa y activación accidental de escritura web. |
| `JointController.cpp` | Arranque con OE deshabilitado, HOME seguro, mapa y ajustes en PROGMEM, I²C 400 kHz, actualización diferencial, programación con `millis()`. | Tirones de arranque, I²C dentro de timer y tráfico PWM redundante. |
| `JointController.h` | Estado del planificador, caché del último PWM y API de servicio. | Acoplamiento con `Ticker` y falta de control de habilitación. |
| `MotionController.cpp` | Interpolación no bloqueante validada, 16 bits para pasos, transición mínima de un paso, final exacto, manejo de errores de lectura. | División por cero, overflow a 255 pasos y deriva por redondeo. |
| `MotionController.h` | Contador `uint16_t`, retorno de validación de frame e inclusión del tipo completo `Motion`. | Tipos incompletos y desbordamiento. |
| `Motion.cpp` | Límites corregidos, inicialización completa, validación de loop/jump, serialización por bloques de 30 bytes y lecturas exactas. | Escrituras fuera de arreglo y seis bytes finales de frame sin persistir. |
| `ExternalFS.cpp` | Archivos creados individualmente, escritura acotada, `File&`, resultados de I/O comprobables y `yield()` durante aprovisionamiento. | Copias de handle, lecturas parciales y consumo de pila/RAM innecesario. |
| `ExternalFs.h` | Tipos de retorno enteros, constantes de bloque y `motion.bin` de 256 KB. | Errores truncados a `char` y partición SPIFFS excesiva. |
| `Protocol.cpp` | Tablas de comandos/longitudes en PROGMEM, validación de índices, aborto limpio y protección de buffer. | Desbordamiento circular silencioso y RAM desperdiciada. |
| `Parser.cpp` | Búsqueda binaria corregida, acceso PROGMEM, validación de nulos/longitud y signo hexadecimal portable. | Error de límite, lecturas inválidas y comportamiento indefinido. |
| `Parser.h` | Tabla compacta con ancho fijo y parámetros explícitos. | Dependencia de punteros a cadenas residentes en RAM. |
| `Interpreter.cpp` | La cola avanza solo si el movimiento pudo comenzar. | Pérdida silenciosa de códigos cuando un slot no se puede leer. |
| `AccelerationGyroSensor.cpp` | Camino legado cooperativo y helper compilado solo cuando se usa. | Espera activa en una función futura. |
| `Profiler.cpp` | Impresión portable de puntero y limpieza de tipos. | Conversión de puntero dependiente de arquitectura. |
| `Pin.h` | Limpieza de calificadores de retorno. | Advertencias que ocultaban problemas reales. |
| `Soul.h` | Limpieza de calificadores de retorno. | Advertencias de compilación. |
| `firmware.h` | Macro `ENSOUL_PLEN2` incluida explícitamente y eliminación de una continuación de línea espuria. | Macro implícitamente indefinida y preprocesado ambiguo. |

## Archivos revisados sin cambios funcionales

| Archivo | Resultado de revisión |
|---|---|
| `AccelerationGyroSensor.h` | Interfaz consistente; el sensor permanece deshabilitado por configuración. |
| `Interpreter.h` | La cola circular de 32 entradas es coherente y potencia de dos. |
| `Motion.h` | Se conserva el layout binario; `static_assert` en `Motion.cpp` vigila 30/112 bytes. |
| `Profiler.h` | Interfaz válida. |
| `Protocol.h` | Buffer de 128 bytes suficiente para el comando mayor de 104 bytes. |
| `Soul.cpp` | Lógica no activa con `ENSOUL_PLEN2=false`; no contiene `delay()`. |

## Compatibilidad deliberadamente preservada

- Los índices de articulación y los HOME originales no se renumeraron.
- Las salidas físicas mantienen el mapa original: PCA9685 canales 0–15 y dos servos GPIO.
- Las direcciones de slots de movimiento no cambian.
- Los archivos `motion.bin` antiguos de 2 MB se aceptan tal como están.
- El protocolo TCP/Serial y sus longitudes permanecen iguales.
