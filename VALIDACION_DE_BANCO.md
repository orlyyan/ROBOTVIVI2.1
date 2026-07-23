# Plan de validación de banco

## Fase 0 — respaldo

- Guardar firmware binario, `motion.bin`, `joint_cfg.bin` y `sys_cfg.bin` cuando sea posible.
- Fotografiar y etiquetar la posición de los 18 conectores.
- Registrar versión de placa, alimentación y orientación de cada servo.

## Fase 1 — lógica sin servos

1. Desconectar el riel de potencia de los servos.
2. Cargar el firmware y abrir Serial a 115200.
3. Confirmar que no existen reinicios por watchdog.
4. Verificar que GPIO13 mantiene OE alto durante el arranque y pasa a bajo después de HOME.
5. Escanear I²C y confirmar PCA9685 en su dirección esperada.
6. Enviar `<VI`; debe responder versión `2.1.0`.
7. Enviar `<JS`; debe devolver 24 configuraciones lógicas.

**Criterio de aceptación:** 10 minutos sin reinicio, heap estable y respuestas completas.

## Fase 2 — señal PWM

Con osciloscopio o analizador lógico:

- frecuencia PCA9685 aproximada: 60 Hz;
- pulsos dentro del rango configurado;
- SDA/SCL a 400 kHz;
- ausencia de ráfagas I²C cuando las posiciones no cambian;
- GPIO12 y GPIO14 sin pulsos hasta finalizar la espera de arranque.

## Fase 3 — un servo sin carga

1. Conectar masa común entre ESP8266, PCA9685 y UBEC.
2. Conectar un solo servo, sin brazo mecánico si es posible.
3. Encender primero la lógica y luego la potencia de servos.
4. Enviar `$HP`.
5. Probar una orden pequeña, por ejemplo `$AN00000`, y luego variaciones dentro del rango calibrado.

**Detener inmediatamente** si el servo golpea un tope, vibra de forma sostenida o el riel cae por debajo del valor seguro.

## Fase 4 — crecimiento progresivo

Conectar 2, 4, 8 y 18 servos. En cada etapa registrar:

- tensión del riel en reposo y durante movimiento;
- pico de corriente;
- temperatura del UBEC, cables y conectores;
- reinicios del ESP8266;
- jitter o pérdida de órdenes.

## Fase 5 — movimientos

- Leer slots con `<MO00`, `<MO01`, etc.
- Ejecutar primero un slot conocido con el robot suspendido o asegurado.
- Verificar transiciones de 0, 40, 1,000 y 65,535 ms en un movimiento de prueba.
- Confirmar que el último ángulo coincide exactamente con el frame almacenado.
- Probar loop, stop y secuencia del intérprete.

## Fase 6 — red

- Credenciales válidas: conexión STA sin bloquear control de servos.
- Credenciales inválidas: 10 s de intento, 30 s de SmartConfig y modo AP de respaldo.
- AP: SSID `JRobot-N-XXXXXX`, clave `12345678xyz`, TCP 23.
- Mantener una sesión TCP durante 30 minutos enviando comandos válidos e inválidos.
- Confirmar que un cliente TCP adicional se rechaza sin expulsar al cliente activo.

## Fase 7 — resistencia

- 2 horas en HOME.
- 30 minutos de movimientos repetitivos de baja carga.
- Desconexión/reconexión de Wi-Fi.
- Reinicio de alimentación de lógica con el UBEC de servos apagado.
- Reinicio de lógica con el UBEC encendido, observando que no haya movimiento previo a HOME.

## Registro mínimo

| Prueba | Resultado | Tensión mínima | Corriente pico | Temperatura máxima | Observaciones |
|---|---|---:|---:|---:|---|
| Lógica |  |  |  |  |  |
| 1 servo |  |  |  |  |  |
| 4 servos |  |  |  |  |  |
| 8 servos |  |  |  |  |  |
| 18 servos |  |  |  |  |  |
| Red 30 min |  |  |  |  |  |
| Resistencia |  |  |  |  |  |
