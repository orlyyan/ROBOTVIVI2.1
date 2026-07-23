# ViVi Firmware 2.1 Industrial

Versión integrada y endurecida del firmware original del robot ViVi, orientada a la placa **ESP8266/ESP-12E + PCA9685 + dos salidas Servo GPIO**. Mantiene el protocolo usado por la aplicación ViVi y el modelo lógico original de 24 articulaciones, de las cuales 18 tienen salida física.

> Esta entrega no migra todavía al ESP32-S3 ni al Pololu Mini Maestro. Es la evolución coherente del firmware ESP8266 real que sirvió como base. La futura migración puede conservar el parser, el motor de movimientos y la máquina de estados, sustituyendo únicamente la capa de hardware de servos y red.

## Objetivos cumplidos

### 1. Tablas constantes en memoria flash

Se trasladaron a `PROGMEM`:

- símbolos y longitudes de comandos;
- configuración inicial de las 24 articulaciones lógicas;
- mapa articulación-salida de servo;
- contraseña predeterminada del punto de acceso.

Esto reduce el consumo permanente de RAM del ESP8266.

### 2. Eliminación del uso intensivo de `String`

La lógica interna utiliza buffers `char` de tamaño fijo, `snprintf`, copia acotada y validación de longitud. Solo quedan cuatro usos de `String`, todos impuestos por la interfaz de `ESP8266WebServer`.

### 3. Ejecución no bloqueante

- No existen llamadas a `delay()`.
- Se eliminó `Ticker` del control de servos y de la gestión Wi-Fi.
- Las tareas periódicas se atienden desde `loop()` mediante `millis()`.
- Wi-Fi usa una máquina de estados: credenciales guardadas, SmartConfig y respaldo en modo AP.
- Serial y TCP se procesan con presupuestos máximos de bytes por iteración para no bloquear Wi-Fi ni servos.

La creación inicial de archivos SPIFFS se realiza de forma cooperativa con `yield()`; es una tarea de aprovisionamiento, no una espera activa del ciclo normal.

### 4. Actualización diferencial de servos

Cada ciclo compara el valor objetivo con el último valor enviado. El PCA9685 o los servos GPIO solo reciben una nueva orden cuando el valor cambió. El bus I²C funciona a 400 kHz y nunca se usa desde una interrupción o callback de temporizador.

## Endurecimientos adicionales

- Salidas PCA9685 deshabilitadas durante el arranque mediante `OE` y habilitadas después de cargar HOME.
- Espera de seguridad inicial de 500 ms sin `delay()`.
- Validación estricta de índices, longitudes, cabeceras y lecturas completas de SPIFFS.
- Corrección de dos escrituras fuera de rango en `Motion::Header`.
- Corrección de división entre cero en movimientos con transición menor de un ciclo.
- Contador de transición ampliado a 16 bits; una transición de 65,535 ms genera 1,639 pasos, no se desborda a 8 bits.
- Último paso de cada frame fuerza el ángulo exacto y elimina error acumulado por redondeo.
- Conversión hexadecimal con signo portable y sin desplazamientos indefinidos.
- Serialización de frames corregida: ahora se guardan los 112 bytes completos, incluidos los ocho `device_value`.
- `motion.bin` dimensionado a 256 KB. Los 90 movimientos × 20 frames requieren 233,280 bytes. Los archivos antiguos de 2 MB siguen siendo válidos y no se truncan.
- Editor web y actualización OTA desactivados de forma predeterminada para evitar endpoints de escritura sin autenticación.

## Compatibilidad de comunicación

- Serial: **115200 baudios**.
- TCP: **puerto 23**.
- UDP de identificación: **puerto 6000**.
- Comandos sin espacios, `\r` ni `\n`.
- Punto de acceso de respaldo: `JRobot-N-XXXXXX` o `JRobot-M-XXXXXX`.
- Contraseña compatible: `12345678xyz`.

Familias conservadas:

- Control: `$AD`, `$AN`, `$HP`, `$MP`, `$MS`, `$PM`, `$SM`.
- Intérprete: `#PO`, `#PU`, `#RI`.
- Escritura: `>HO`, `>IN`, `>JS`, `>MA`, `>MF`, `>MH`, `>MI`.
- Lectura: `<JS`, `<MO`, `<VI`.

Ejemplos:

```text
$HP
$PM00
<VI
<MO00
$AN00000
```

## Hardware objetivo

- NodeMCU ESP8266 / ESP-12E compatible con la placa ViVi.
- PCA9685 en I²C: SDA GPIO4, SCL GPIO5.
- OE del PCA9685: GPIO13.
- Servos directos: GPIO12 y GPIO14.
- LED de estado: GPIO16.
- Alimentación de servos independiente mediante UBEC; **masa común** con el ESP8266.

El UBEC de 6 V / 10 A no debe alimentar el ESP8266 a través de un pin de 3.3 V. La potencia de los servos debe ir al riel de servos de la placa, con cableado y conectores adecuados a la corriente.

## Preparación del entorno

1. Instalar el core Arduino para ESP8266.
2. Seleccionar la placa equivalente a **NodeMCU 1.0 (ESP-12E Module)**.
3. Instalar `Adafruit PWM Servo Driver Library`.
4. Usar una distribución de flash con al menos **1 MB de SPIFFS**.
5. Abrir `ViVi_Firmware_2_1_Industrial.ino`.
6. Compilar antes de conectar la potencia de los servos.

Dependencias provistas por el core o el IDE:

- `Arduino`, `Wire`, `Servo`, `FS/SPIFFS`;
- `ESP8266WiFi`, `WiFiClient`, `WiFiUDP`, `ESP8266WebServer`;
- `Adafruit_PWMServoDriver`.

## Carga segura recomendada

1. Respaldar el firmware y los archivos actuales del robot.
2. Desconectar el UBEC o retirar los conectores de los servos.
3. Cargar el firmware y abrir el monitor serie a 115200.
4. Confirmar montaje SPIFFS, carga de ajustes y ausencia de reinicios.
5. Esperar la conexión Wi-Fi o el modo AP de respaldo.
6. Probar `$HP`, `<VI` y una articulación sin carga mecánica.
7. Conectar progresivamente 1, 2, 4, 8 y finalmente 18 servos.
8. Medir la caída de tensión y la temperatura del UBEC, conectores y cableado.

## Opciones de seguridad web

En `System.h`:

```cpp
#define VIVI_ENABLE_WEB_EDITOR 0
#define VIVI_ENABLE_OTA_UPDATE 0
```

No se recomienda habilitarlas en una red real hasta agregar autenticación. El TCP de control original tampoco cifra ni autentica órdenes; debe usarse en una red aislada o de laboratorio.

## Estado de validación

La entrega pasó:

- compilación completa en entorno anfitrión con dobles de las API Arduino/ESP8266;
- `-Wall -Wextra -Wpedantic -Werror`;
- enlace y ejecución del firmware simulado;
- pruebas con AddressSanitizer y UndefinedBehaviorSanitizer;
- regresiones de parser, almacenamiento y transiciones.

No fue posible compilar con el core real de ESP8266 en este entorno porque el toolchain Arduino y las librerías de placa no están instalados. Tampoco se ha probado todavía sobre la PCB física y los 18 servos. La validación de banco descrita en `VALIDACION_DE_BANCO.md` sigue siendo obligatoria.
