// ============================================================
// Arduino UNO - Elegoo Smart Robot Car V4 + MPU6050
// - Busca las 2 líneas rojas y va por el medio.
// - Al perder la pista, hace barrido de 115° con MPU6050.
// - Si tras el barrido no encuentra las 2 líneas, envía "R1"
//   para habilitar el seguimiento de 1 sola línea como respaldo.
// ============================================================
#include <Servo.h>   // Librería para controlar el servomotor de la cámara
#include <FastLED.h> // Librería para controlar el LED RGB NeoPixel
#include <Wire.h>    // Librería para comunicación I2C con el sensor MPU6050

// Banderas de habilitación y modos de prueba/configuración
#define USAR_RGB 1
#define TEST_GIRO 0
#define INVERTIR_GIRO 0
#define USAR_MPU6050 1

// Dirección I2C, sensibilidad del giroscopio en eje Z y ángulos límite de barrido
const uint8_t MPU6050_ADDR = 0x68;
const float GYRO_Z_SENS = 131.0f;
const float ANGULO_BARRIDO_OBJ = 115.0f;
const float ANGULO_RETORNO_MAX = 115.0f;

// ---------------- 6 NIVELES: VELOCIDAD + BRILLO RGB ----------------
const int NIVELES_VEL[]    = {88, 76, 66, 58, 48, 40};
const int NIVELES_BRILLO[] = {60, 45, 30, 18, 10, 5};
const int N_NIVELES = 6;
int indiceNivel = 3;

// ---------------- AJUSTES DE GIRO Y CURVAS CERRADAS ----------------
const int FRENO_AMARILLO    = 10;
const int FRENO_CURVA       = 1;
const int KP                = 5;
const int AJUSTE_MAX        = 115;
const int RUEDA_INT_MIN     = 26;
const int ZONA_MUERTA       = 4;

// Tiempo que se retiene el estado de línea antes de considerar pérdida
const unsigned long TIEMPO_RETENCION = 240;

// Parámetros de posición y movimiento suave del servomotor
const int SERVO_CENTRO   = 90;
const int SERVO_AMPLITUD = 22;
const int SERVO_PASO     = 1;
const int SERVO_PERIODO  = 30;

// Umbrales y tiempos de indicación visual con el LED RGB
const int UMBRAL_VERDE   = 10;
const int ROJO_DESPUES_MS = 150;
const int PULSO_RGB_MS    = 0;

// ---------------- PINES ----------------
// Definición de pines de servomotor, driver de motores, LED RGB y botón
const int PIN_SERVO = 10;
const int PIN_STBY  = 3;

const int PWM_DER = 5;
const int DIR_DER = 7;
const int PWM_IZQ = 6;
const int DIR_IZQ = 8;

const int PIN_RGB = 4;
const int PIN_BOTON = 2;
#define NUM_LEDS 1
const int LED = 13;

// Objetos de control para servomotor y LED direccionable
Servo camServo;
CRGB leds[NUM_LEDS];

// Constantes de estados de color y variables de control de botón/LED
const int RGB_APAGADO  = 0;
const int RGB_VERDE    = 1;
const int RGB_AMARILLO = 2;
const int RGB_ROJO     = 3;
const int RGB_AZUL     = 4;
const int RGB_BLANCO   = 5;
int estadoRGB = -1;
bool botonAntes = HIGH;
unsigned long tBoton = 0;
unsigned long tFlashVel = 0;

// Variables de seguimiento de línea, temporizadores y búfer serial
int centroFiltrado = 50;
int ultimoError = 0;
bool huboLinea = false;
unsigned long ultimaLinea = 0;
unsigned long ultimoDato = 0;

char bufferSerial[8];
byte idx = 0;

// Variables de estado del servomotor
int anguloServo = SERVO_CENTRO;
int direccionServo = SERVO_PASO;
unsigned long ultimoPasoServo = 0;

// Variables de calibración, integración angular y estado del barrido con MPU6050
bool mpuOk = false;
float gyroZOffset = 0.0f;
float anguloBarridoAbs = 0.0f;
unsigned long ultimoMicrosMPU = 0;
bool enBarridoDirigido = false;
int sentidoBarrido = 0;
bool faseRetornoBarrido = false;
bool respaldoSolicitado = false;

// Obtiene la velocidad base y el brillo correspondientes al nivel seleccionado
int getVelBase() { return NIVELES_VEL[indiceNivel]; }
int getBrilloActual() { return NIVELES_BRILLO[indiceNivel]; }

// Calcula la velocidad mínima permitida en curva proporcional a la velocidad base
int getVelCurvaMin() {
  int base = getVelBase();
  int minCurva = (base * 60) / 100;
  if (minCurva < 28) minCurva = 28;
  if (minCurva > base) minCurva = base;
  return minCurva;
}

// Lee dos bytes crudos del giroscopio en el eje Z vía I2C
bool leerGyroZRaw(int16_t &gzRaw) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)2, (uint8_t)true) != 2) return false;
  gzRaw = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

// Inicializa el MPU6050, despierta el sensor y calcula el offset en reposo
void iniciarMPU6050() {
#if USAR_MPU6050
  Wire.begin();
  Wire.setClock(400000);
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    mpuOk = false;
    return;
  }
  delay(50);
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    mpuOk = false;
    return;
  }
  delay(100);

  long suma = 0;
  int muestras = 0;
  for (int i = 0; i < 80; i++) {
    int16_t gz;
    if (leerGyroZRaw(gz)) {
      suma += gz;
      muestras++;
    }
    delay(5);
  }
  if (muestras > 0) {
    gyroZOffset = (float)suma / (float)muestras;
    mpuOk = true;
  } else {
    mpuOk = false;
  }
  ultimoMicrosMPU = micros();
#endif
}

// Integra la velocidad angular del eje Z en el intervalo dt para obtener el cambio de ángulo
float actualizarAnguloMPU() {
#if USAR_MPU6050
  unsigned long ahora = micros();
  float dt = (ahora - ultimoMicrosMPU) / 1000000.0f;
  ultimoMicrosMPU = ahora;
  if (!mpuOk || dt <= 0.0f || dt > 0.25f) return 0.0f;

  int16_t gzRaw;
  if (!leerGyroZRaw(gzRaw)) return 0.0f;
  float degPerSec = ((float)gzRaw - gyroZOffset) / GYRO_Z_SENS;
  if (fabs(degPerSec) < 0.8f) degPerSec = 0.0f;
  return degPerSec * dt;
#else
  return 0.0f;
#endif
}

// Reinicia las banderas y acumuladores del barrido asistido por giroscopio
void resetearBarridoMPU() {
  enBarridoDirigido = false;
  faseRetornoBarrido = false;
  anguloBarridoAbs = 0.0f;
  sentidoBarrido = 0;
  respaldoSolicitado = false;
  ultimoMicrosMPU = micros();
}

// Configura puerto serial, servomotor, pines de motores, LED RGB y MPU6050
void setup() {
  Serial.begin(9600);

  camServo.attach(PIN_SERVO);
  camServo.write(SERVO_CENTRO);
  delay(300);

  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  pinMode(PWM_DER, OUTPUT);
  pinMode(DIR_DER, OUTPUT);
  pinMode(PWM_IZQ, OUTPUT);
  pinMode(DIR_IZQ, OUTPUT);
  pinMode(LED, OUTPUT);

  FastLED.addLeds<NEOPIXEL, PIN_RGB>(leds, NUM_LEDS);
  FastLED.setBrightness(getBrilloActual());
  pinMode(PIN_BOTON, INPUT_PULLUP);
  ponerRGB(RGB_BLANCO);
  delay(500);

  iniciarMPU6050();
  delay(200);
  detenerMotores();
}

// Bucle principal: lee serial y botón, actualiza indicadores y decide entre seguir o buscar línea
void loop() {
#if TEST_GIRO
  if ((millis() / 2000) % 2 == 0) seguirLinea(20);
  else                            seguirLinea(80);
  return;
#endif

  leerSerial();
  leerBoton();

  bool hayDatos  = (millis() - ultimoDato) < 500;
  bool veLaLinea = hayDatos && huboLinea && ((millis() - ultimaLinea) < TIEMPO_RETENCION);

  if (!hayDatos)       digitalWrite(LED, LOW);
  else if (veLaLinea)  digitalWrite(LED, HIGH);
  else                 digitalWrite(LED, (millis() / 150) % 2);

  int estadoDeseado;
  if ((millis() - tFlashVel) < 180) {
    estadoDeseado = RGB_BLANCO;
  } else if (!hayDatos) {
    estadoDeseado = RGB_AZUL;
  } else if (!veLaLinea || (millis() - ultimaLinea) > ROJO_DESPUES_MS) {
    estadoDeseado = RGB_ROJO;
  } else if (abs(centroFiltrado - 50) > UMBRAL_VERDE) {
    estadoDeseado = RGB_AMARILLO;
  } else {
    estadoDeseado = RGB_VERDE;
  }

  bool visible = (PULSO_RGB_MS == 0) || ((millis() % 1000) < (unsigned long)PULSO_RGB_MS);
  ponerRGB(visible ? estadoDeseado : RGB_APAGADO);

  if (veLaLinea) {
    resetearBarridoMPU();
    volverServoAlCentro();
    seguirLinea(centroFiltrado);
  } else {
    buscarLinea();
  }
}

// Detecta pulsación del botón para ciclar entre los 6 niveles de velocidad y brillo
void leerBoton() {
  bool actual = digitalRead(PIN_BOTON);
  if (actual == LOW && botonAntes == HIGH && (millis() - tBoton) > 220) {
    tBoton = millis();
    indiceNivel = (indiceNivel + 1) % N_NIVELES;
    FastLED.setBrightness(getBrilloActual());
    FastLED.show();
    tFlashVel = millis();
  }
  botonAntes = actual;
}

// Actualiza el color del LED RGB NeoPixel únicamente cuando cambia el estado
void ponerRGB(int estado) {
#if !USAR_RGB
  estado = RGB_APAGADO;
#endif
  if (estado == estadoRGB) return;
  estadoRGB = estado;
  switch (estado) {
    case RGB_VERDE:    leds[0] = CRGB(0, 255, 0);    break;
    case RGB_AMARILLO: leds[0] = CRGB(255, 140, 0);  break;
    case RGB_ROJO:     leds[0] = CRGB(255, 0, 0);    break;
    case RGB_AZUL:     leds[0] = CRGB(0, 0, 255);    break;
    case RGB_BLANCO:   leds[0] = CRGB(255, 255, 255);break;
    default:           leds[0] = CRGB::Black;        break;
  }
  FastLED.show();
}

// Lee líneas terminadas en '\n' por serial y filtra el centro normalizado (0-100)
void leerSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      bufferSerial[idx] = '\0';
      if (idx > 0) {
        int valor = atoi(bufferSerial);
        ultimoDato = millis();
        if (valor >= 0 && valor <= 100) {
          centroFiltrado = (centroFiltrado + valor * 2) / 3;
          ultimaLinea = millis();
          huboLinea = true;
        }
      }
      idx = 0;
    } else if (c == '-' || (c >= '0' && c <= '9')) {
      if (idx < sizeof(bufferSerial) - 1) bufferSerial[idx++] = c;
    }
  }
}

// Calcula el ajuste diferencial de velocidad para mantener el centro en 50
void seguirLinea(int centro) {
  int error = centro - 50;
#if INVERTIR_GIRO
  error = -error;
#endif
  if (abs(error) > ZONA_MUERTA) {
    ultimoError = error;
  }

  int velBase = getVelBase();
  int velCurvaMin = getVelCurvaMin();

  if (abs(error) <= ZONA_MUERTA) {
    moverMotores(velBase, velBase);
    return;
  }

  bool enAmarillo = (abs(error) > UMBRAL_VERDE);
  int baseActual = enAmarillo ? max(velCurvaMin, velBase - FRENO_AMARILLO) : velBase;

  int vel = baseActual - constrain(abs(error) * FRENO_CURVA, 0, max(0, baseActual - velCurvaMin));
  int ruedaIntMinActual = min(RUEDA_INT_MIN, vel);
  int ajuste = constrain(abs(error) * KP, 0, min(AJUSTE_MAX, vel - ruedaIntMinActual));

  if (error > 0) moverMotores(vel + ajuste, vel - ajuste);
  else           moverMotores(vel - ajuste, vel + ajuste);
}

// Ejecuta el barrido angular hacia el último error y solicita respaldo "R1" si no encuentra las 2 líneas
void buscarLinea() {
  int velCurvaMin = getVelCurvaMin();
  float dAng = actualizarAnguloMPU();

  if (!enBarridoDirigido && !respaldoSolicitado && huboLinea && abs(ultimoError) > ZONA_MUERTA) {
    enBarridoDirigido = true;
    faseRetornoBarrido = false;
    anguloBarridoAbs = 0.0f;
    sentidoBarrido = (ultimoError > 0) ? 1 : -1;
    ultimoMicrosMPU = micros();
    dAng = 0.0f;
  }

  if (enBarridoDirigido) {
    if (mpuOk) {
      anguloBarridoAbs += fabs(dAng);
    } else {
      anguloBarridoAbs += 0.16f;
    }

    int dirActual = faseRetornoBarrido ? -sentidoBarrido : sentidoBarrido;
    int velGiro = max(48, velCurvaMin + 14);

    if (!faseRetornoBarrido) {
      if (dirActual > 0) moverMotores(velGiro, -velGiro / 2);
      else               moverMotores(-velGiro / 2, velGiro);

      if (anguloBarridoAbs >= ANGULO_BARRIDO_OBJ) {
        faseRetornoBarrido = true;
        anguloBarridoAbs = 0.0f;
      }
    } else {
      if (dirActual > 0) moverMotores(velGiro, -velGiro / 2);
      else               moverMotores(-velGiro / 2, velGiro);

      if (anguloBarridoAbs >= ANGULO_RETORNO_MAX) {
        enBarridoDirigido = false;
        faseRetornoBarrido = false;
        anguloBarridoAbs = 0.0f;
        // Tras agotar el barrido sin reencontrar las 2 líneas, habilitamos respaldo de 1 línea
        if (!respaldoSolicitado) {
          respaldoSolicitado = true;
          Serial.println("R1");
        }
      }
    }
    volverServoAlCentro();
    return;
  }

  // Búsqueda alternada suave si aún no entra ningún dato en modo respaldo
  if ((millis() / 450) % 2 == 0) moverMotores(40, 64);
  else                           moverMotores(64, 40);

  if (millis() - ultimoPasoServo >= SERVO_PERIODO) {
    ultimoPasoServo = millis();
    anguloServo += direccionServo;
    if (anguloServo >= SERVO_CENTRO + SERVO_AMPLITUD ||
        anguloServo <= SERVO_CENTRO - SERVO_AMPLITUD) {
      direccionServo = -direccionServo;
    }
    camServo.write(anguloServo);
  }
}

// Regresa gradualmente el servomotor de la cámara a su posición central
void volverServoAlCentro() {
  if (anguloServo == SERVO_CENTRO) return;
  if (millis() - ultimoPasoServo >= SERVO_PERIODO) {
    ultimoPasoServo = millis();
    if (anguloServo < SERVO_CENTRO) anguloServo++;
    else                            anguloServo--;
    camServo.write(anguloServo);
  }
}

// Aplica dirección y PWM acotado a ambos motores habilitando el pin STBY del driver
void moverMotores(int velIzq, int velDer) {
  digitalWrite(PIN_STBY, HIGH);

  digitalWrite(DIR_IZQ, velIzq >= 0 ? HIGH : LOW);
  analogWrite(PWM_IZQ, constrain(abs(velIzq), 0, 255));

  digitalWrite(DIR_DER, velDer >= 0 ? HIGH : LOW);
  analogWrite(PWM_DER, constrain(abs(velDer), 0, 255));
}

// Detiene ambos motores estableciendo su ciclo de trabajo PWM en cero
void detenerMotores() {
  analogWrite(PWM_DER, 0);
  analogWrite(PWM_IZQ, 0);
}
