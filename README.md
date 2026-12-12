# Control Cooperativo para Vehículo Móvil con ESP32-S3 CAM y Arduino Uno

Implementación en C++ para un vehículo móvil de visión artificial sobre chasis Elegoo Smart Robot Car V4, donde el módulo ESP32-S3 CAM gestiona la captura y procesamiento visual de doble línea roja y el Arduino Uno ejecuta el control de tracción, servomotor de cámara, indicador RGB NeoPixel y estabilización/barrido con giroscopio MPU6050 mediante enlace serial a 9600 baudios.

## Arquitectura cooperativa

- **Visión artificial y telemetría (ESP32-S3 CAM):** Captura de imagen, detección de pista delimitada por doble línea roja, cálculo del centro normalizado y envío de consignas/estado por UART a 9600 bps (incluyendo respuesta ante solicitud de respaldo `"R1"`).
- **Control motriz e inercial (Arduino Uno):** Recepción de datos seriales, control PWM de motores vía driver con pin `STBY`, movimiento del servomotor de cámara, señalización RGB NeoPixel, selección de 6 niveles de velocidad/brillo y barrido angular con giroscopio MPU6050 al perder referencia.

## Archivos del repositorio

- `Camara_Vega_7_comentado.ino`: rutina de seguimiento de línea, selección de 6 niveles de velocidad y brillo RGB mediante botón, barrido angular asistido por giroscopio MPU6050 (115°), retorno y envío de respaldo `"R1"` tras agotar el barrido sin localizar las dos líneas.
- `Arduino_Vega_7_comentado.ino`: variante con filtro de rampa exponencial en motores (`SUAVIZADO_MOTOR`), espera previa antes de barrer, pivote sobre su propio eje con impulso de arranque (`IMPULSO_ARRANQUE`) y barrido angular de 95° asistido por MPU6050.

## Hardware y conexiones principales

- **Nodos de control:** ESP32-S3 CAM (visión y enlace serial a 9600 bps) + Arduino Uno (ATmega328P) sobre chasis Elegoo Smart Robot Car V4.
- **Actuación motriz:** Driver puente H con pin `STBY` en `3`, motor derecho en `PWM_DER = 5` / `DIR_DER = 7` y motor izquierdo en `PWM_IZQ = 6` / `DIR_IZQ = 8`.
- **Servomotor y periféricos:** Servo de cámara en pin `10`, LED RGB NeoPixel en pin `4`, botón de niveles en pin `2` (con `INPUT_PULLUP`) y sensor inercial MPU6050 por bus I2C (`0x68`).

## Entorno y compilación

- **Entorno:** Arduino IDE (con soporte de placas para ESP32-S3 y AVR/Arduino Uno).
- **Librerías requeridas:** `Servo`, `FastLED` y `Wire`.
