# Control Cooperativo para Vehículo Móvil con Arduino Uno y MPU6050

Implementación en C++ para control de navegación sobre pista delimitada por doble línea roja utilizando un chasis Elegoo Smart Robot Car V4, driver de motores TB6612FNG, servomotor de cámara, indicador RGB NeoPixel y sensor inercial MPU6050 comunicados vía serial a 9600 baudios.

## Archivos del repositorio

- `Camara_Vega_7_comentado.ino`: control de seguimiento de línea, selección de 6 niveles de velocidad y brillo RGB mediante botón, barrido angular asistido por giroscopio MPU6050 (115°), retorno y envío de respaldo `"R1"` tras agotar el barrido sin localizar las dos líneas.
- `Arduino_Vega_7_comentado.ino`: variante con filtro de rampa exponencial en motores (`SUAVIZADO_MOTOR`), espera previa antes de barrer, pivote sobre su propio eje con impulso de arranque (`IMPULSO_ARRANQUE`) y barrido angular de 95° asistido por MPU6050.

## Hardware y conexiones principales

- **Microcontrolador:** Arduino Uno (ATmega328P) con comunicación serial a 9600 bps.
- **Actuación motriz:** Driver puente H con pin `STBY` en `3`, motor derecho en `PWM_DER = 5` / `DIR_DER = 7` y motor izquierdo en `PWM_IZQ = 6` / `DIR_IZQ = 8`.
- **Servomotor y periféricos:** Servo de cámara en pin `10`, LED RGB NeoPixel en pin `4`, botón de niveles en pin `2` (con `INPUT_PULLUP`) y sensor inercial MPU6050 por bus I2C (`0x68`).

## Entorno y compilación

- **Entorno:** Arduino IDE.
- **Librerías requeridas:** `Servo`, `FastLED` y `Wire`.
