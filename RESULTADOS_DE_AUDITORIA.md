# Resultados de auditoría

## Auditoría estática

- 25 archivos fuente/cabecera revisados.
- 0 llamadas a `delay()`.
- 0 referencias a `Ticker`.
- 4 usos reales de `String`, limitados a fronteras de `ESP8266WebServer`.
- 16 referencias a `PROGMEM`/lectura desde flash.
- Una única llamada física a `pwm.setPWM()`, protegida por comparación diferencial.
- Tamaño total del código fuente: aproximadamente 5,290 líneas antes de esta documentación.

## Compilación anfitriona

Todos los `.cpp` y el sketch se compilaron y enlazaron con dobles de las API Arduino/ESP8266 usando:

```text
-std=gnu++11 -Wall -Wextra -Wpedantic -Werror
```

Resultado: **aprobado sin advertencias**.

## Pruebas dinámicas

Ejecutadas con AddressSanitizer y UndefinedBehaviorSanitizer:

- parser de símbolos en mayúsculas/minúsculas;
- conversión `0x2E = 46`;
- enteros hexadecimales con signo de 12 bits;
- round-trip completo de `Motion::Header`;
- round-trip de los 112 bytes de `Motion::Frame`;
- conservación de los ocho `device_value`;
- transición 0 ms: un paso seguro;
- transición 65,535 ms: 1,639 pasos, superior al antiguo límite de 255;
- arranque y diez iteraciones del firmware completo simulado.

Resultado: **aprobado; sin accesos fuera de rango ni comportamiento indefinido detectado**.

## Hallazgos corregidos durante las pruebas

1. Desplazar a la izquierda un ángulo negativo en el formato de punto fijo producía comportamiento indefinido. Se sustituyó por multiplicación segura.
2. `Header::init()` escribía `name[NAME_LENGTH]` y `stop_flags[2]`, ambos fuera de sus arreglos.
3. El cálculo de bloques usaba 32 como carga útil aunque cada slot conserva 30 bytes; se perdían seis bytes finales de cada frame.
4. Una transición menor de 40 ms generaba cero pasos y división entre cero.
5. El contador de pasos era de 8 bits y truncaba movimientos largos.

## Limitaciones de la auditoría

- Los dobles de prueba verifican C++ y contratos utilizados, pero no reemplazan el core real ESP8266.
- No se generó un binario `.bin` para la placa porque el toolchain de ESP8266 no está disponible en este entorno.
- No se han medido formas de onda, corriente, temperatura ni comportamiento mecánico real.
