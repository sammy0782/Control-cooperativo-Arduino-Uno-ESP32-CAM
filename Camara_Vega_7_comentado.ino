// ============================================================
// ESP32-S3 CAM (Elegoo ESP32S3-Camera V1.3) - Línea Roja v4.5 + UDP
// - vflip / hmirror configurables para orientación correcta
// - Prioriza detectar ambas líneas rojas (incluso cercanas) y va por el medio
// - Si solo hay 1 línea, sigue esa línea con ganancia para curvas cerradas
// - Envía por Wi-Fi (UDP) el mapa de detección a VS Code
//
// Protocolo con el Arduino: "0..100\n" si hay pista, "-1\n" si no.
// Arduino IDE: ESP32S3 Dev Module | USB CDC On Boot: Enabled (solo para DEBUG)
//              Flash 8MB | Partition 8M with spiffs | PSRAM: OPI PSRAM
// ============================================================
#include "esp_camera.h" // Librería oficial para inicializar y capturar cuadros de la cámara ESP32
#include <WiFi.h>       // Permite conectar el ESP32-S3 a una red Wi-Fi en modo estación
#include <WiFiUdp.h>    // Permite enviar datagramas UDP por red hacia la PC
#include <math.h>       // Funciones matemáticas estándar (sqrt, fabs, roundf)

// UART hacia el Arduino (conector P1 del módulo): RX = GPIO3, TX = GPIO40
#define RX_PIN_ESP 3  // Pin de recepción serial en el ESP32-S3
#define TX_PIN_ESP 40 // Pin de transmisión serial hacia el Arduino Uno

// ---------------- WI-FI Y ENVÍO DE MAPA UDP ----------------
#define ENVIAR_MAPA_UDP 1 // 1 = habilita el envío periódico del mapa por UDP; 0 = deshabilitado
const char* WIFI_SSID     = "TU_WIFI";      // Nombre (SSID) de la red Wi-Fi
const char* WIFI_PASS     = "TU_PASSWORD";  // Contraseña de la red Wi-Fi
const char* PC_IP         = "192.168.1.50"; // Dirección IP destino de la PC que recibe el mapa UDP
const uint16_t UDP_PORT   = 4210;           // Puerto UDP donde escucha el script receptor
const unsigned long INTERVALO_UDP_MS = 80; // Tiempo mínimo entre envíos UDP (~12.5 fps) para no saturar Wi-Fi

// 1 = imprime en el Monitor Serial del PC lo que ve la cámara y por qué rechaza
#define DEBUG 0 // Activa (1) o desactiva (0) la salida de diagnóstico por USB Serial

// 1 = filtro de color RELATIVO (contraste de rojez respecto a la fila + dominancia R)
// 0 = filtro absoluto de rojo (R, diferencia con G/B y porcentaje relativo)
#define FILTRO_NUEVO 1 // Selecciona entre filtrado cromático relativo por fila (1) o absoluto (0)

// 1 = sube la saturacion y subexpone un poco (el rojo brillante deja de lavarse a rosa)
#define AJUSTAR_CAMARA 1 // Aplica ajustes de imagen al sensor para evitar saturación del rojo

// Color de la cinta que debe seguir el robot:
//   0 = amarillo | 1 = ROJO | 2 = negro (contraste local)
#define COLOR_CINTA 1 // Define el modo de detección: 0 = amarillo, 1 = rojo, 2 = negro

// 1 = invierte verticalmente la imagen del sensor (corrige cámara al revés)
#define VOLTEAR_VERTICAL_CAM 1 // Invierte la imagen en eje vertical (vflip)
// 1 = invierte horizontalmente si izquierda/derecha salen espejadas
#define VOLTEAR_HORIZONTAL_CAM 0 // Invierte la imagen en eje horizontal (hmirror)

// --- Pines de la cámara (esquemático ESP32-S3-WROOM-1 Camera V1.3) ---
#define PWDN_GPIO_NUM     -1 // Sin pin de apagado por software
#define RESET_GPIO_NUM    -1 // Sin pin de reset dedicado
#define XCLK_GPIO_NUM     15 // Reloj maestro enviado al sensor de cámara
#define SIOD_GPIO_NUM     4  // Línea de datos I2C (SCCB) para configurar el sensor
#define SIOC_GPIO_NUM     5  // Línea de reloj I2C (SCCB) para configurar el sensor
#define Y9_GPIO_NUM       16 // Bit de datos de cámara D9 (MSB)
#define Y8_GPIO_NUM       17 // Bit de datos de cámara D8
#define Y7_GPIO_NUM       18 // Bit de datos de cámara D7
#define Y6_GPIO_NUM       12 // Bit de datos de cámara D6
#define Y5_GPIO_NUM       10 // Bit de datos de cámara D5
#define Y4_GPIO_NUM       8  // Bit de datos de cámara D4
#define Y3_GPIO_NUM       9  // Bit de datos de cámara D3
#define Y2_GPIO_NUM       11 // Bit de datos de cámara D2 (LSB)
#define VSYNC_GPIO_NUM    6  // Señal de sincronía vertical de cuadro
#define HREF_GPIO_NUM     7  // Señal de validez de píxeles por fila horizontal
#define PCLK_GPIO_NUM     13 // Reloj de píxel generado por el sensor

#define ANCHO 160 // Ancho de captura en píxeles (resolución QQVGA)
#define ALTO  120 // Alto de captura en píxeles (resolución QQVGA)

// 1 = voltea los bytes del RGB565 (necesario con esta camara; con 0 los colores salen falsos)
#define SWAP_BYTES_RGB565 1 // Intercambia bytes alto/bajo en cada píxel RGB565 de 16 bits

// ---------------- AJUSTES DE LECTURA ----------------
const int FILA_INICIO = 16; // Primera fila horizontal analizada (zona superior / lejana)
const int FILA_FIN    = 104; // Última fila horizontal analizada (zona inferior / cercana)
const int FILA_PASO   = 4;   // Salto entre filas analizadas para agilizar el procesamiento
#define N_FILAS (((FILA_FIN - FILA_INICIO) / FILA_PASO) + 1) // Cantidad total de filas muestreadas

const int Y_LEJOS = 28;      // Fila de referencia lejana para proyectar el centro de pista
const int Y_CERCA = 92;      // Fila de referencia cercana para proyectar el centro de pista
const float PESO_LEJOS = 0.45f; // Peso dado al centro lejano (1 - PESO_LEJOS va al cercano)
const float GANANCIA_GIRO = 1.45f; // Factor de multiplicación del error lateral para curvas cerradas

const int ANCHO_MIN_LINEA = 2; // Ancho mínimo en píxeles para considerar un segmento válido
const int HUECO_MAX       = 7; // Máxima separación en píxeles permitida dentro de un mismo segmento

// Ajuste para detectar pares de líneas rojas (incluso cercanas) y evitar líneas ajenas
const int   SEPARACION_MIN      = 6;     // Separación mínima (px) válida entre línea izquierda y derecha
const int   SEPARACION_MAX      = 115;   // Separación máxima (px) válida entre ambas líneas
const float ANCHO_PISTA_INICIAL = 34.0f; // Semiancho/ancho de referencia inicial por fila
const float TOL_SEPARACION      = 0.85f; // Tolerancia relativa permitida frente a la separación esperada

// ---------------- AJUSTES DE GEOMETRÍA Y VALIDACIÓN ----------------
inline float factorFila(int y) {
  return 0.50f + 0.007f * (float)y; // Escala geométrica según profundidad de la fila y en la imagen
}

const int   ANCHO_MAX_LINEA   = 26;    // Ancho máximo (px) permitido para una franja de cinta
const int   MIN_FILAS         = 4;     // Mínimo de filas con detección para intentar regresión lineal
const int   MIN_FILAS_DOS     = 1;     // Mínimo de filas con par de líneas al iniciar seguimiento
const float RESIDUO_MAX       = 45.0f; // Error cuadrático medio máximo (px) tolerable en el ajuste lineal
const float PENDIENTE_MAX     = 3.6f;  // Pendiente máxima absoluta permitida para la recta de centro
const int   SALTO_MAX         = 70;    // Cambio máximo (px) entre centros consecutivos antes de exigir confirmación
const int   FRAMES_CONFIRMAR  = 2;     // Cuadros consecutivos necesarios para validar un salto grande
const int   FRAMES_SIGUIENDO  = 7;     // Cuadros de memoria de seguimiento activo tras perder pista

// Filtro ROJO relativo / contraste de rojez (COLOR_CINTA 1, FILTRO_NUEVO 1)
const int DELTA_ROJEZ  = 20; // Incremento mínimo de rojez sobre el promedio de la fila
const int RZ_MIN       = 24; // Valor mínimo de índice de rojez (R - (G+B)/2)
const int DIF_ROJO_REL = 14; // Dominancia mínima de R sobre max(G, B)
const int G_MAX_ROJEZ  = 82; // Porcentaje máximo de G respecto a R (G*100 <= R*G_MAX_ROJEZ)
const int B_MAX_ROJEZ  = 85; // Porcentaje máximo de B respecto a R (B*100 <= R*B_MAX_ROJEZ)

// Filtro ROJO absoluto / tolerante a luz (COLOR_CINTA 1, FILTRO_NUEVO 0)
const int R_ROJO_MIN    = 55; // Canal rojo mínimo absoluto
const int DIF_ROJO_MIN  = 25; // Diferencia mínima R - max(G, B) en modo absoluto
const int G_MAX_ROJO    = 60; // Límite superior de canal verde en modo absoluto
const int B_MAX_ROJEZ_ABS = 65; // Límite superior de canal azul en modo absoluto
const int REL_ROJO_PORC = 55; // Porcentaje relativo máximo de max(G, B) frente a R

// Filtro AMARILLO (COLOR_CINTA 0)
const int R_MIN_PORC = 55; // Porcentaje mínimo de R frente a G para amarillo
const int V_MIN      = 70; // Luminancia/canal máximo mínimo para aceptar amarillo
const int DIF_MIN    = 25; // Diferencia mínima entre min(R, G) y B
const int B_MAX_PORC = 55; // Porcentaje máximo de B respecto a min(R, G)
const int R_MIN_N    = 45; // Relación mínima de R respecto a G en filtro nuevo
const int G_MIN_N    = 55; // Relación mínima de G respecto a R en filtro nuevo

// Filtro NEGRO por contraste local (COLOR_CINTA 2)
const int VENTANA_1  = 10;       // Radio de ventana local pequeña para contraste oscuro
const int VENTANA_2  = 22;       // Radio de ventana local amplia para contraste oscuro
const int ANCHO_MIN_NEGRO = 5;   // Ancho mínimo (px) de segmento negro válido
const int ANCHO_MAX_NEGRO = 32;  // Ancho máximo (px) de segmento negro válido
const int NEGRO_PORC = 65;       // Porcentaje máximo de luminancia respecto al fondo local
const int BG_MIN     = 50;       // Luminancia mínima del fondo circundante para validar contraste

// Solo DEBUG
long dbgR = 0, dbgG = 0, dbgB = 0, dbgN = 0; // Acumuladores de depuración para valores RGB y píxeles válidos

// Estado entre cuadros
float anchoFila[N_FILAS];       // Historial adaptativo del ancho de referencia por cada fila
float centroPrevio = ANCHO / 2.0f; // Último centro de pista válido (en píxeles)
float pendientePrevia = 0.0f;   // Pendiente filtrada de la trayectoria en cuadros anteriores
int framesSinLinea = 100;       // Contador de cuadros consecutivos sin detección válida
int candidatosSalto = 0;        // Contador de cuadros que confirman un salto brusco de centro
int anchoMaxVisto = 0;          // Mayor ancho de segmento observado en el cuadro actual
bool camaraLista = false;       // Indica si el sensor de cámara inicializó correctamente

// UDP Wi-Fi
WiFiUDP udp;                        // Socket UDP para transmitir el mapa de detección
unsigned long ultimoEnvioUDP = 0;   // Marca de tiempo (millis) del último paquete UDP enviado

// Extrae los canales R, G y B (escalados a 0..255) desde un píxel en formato RGB565
inline void extraerRGB(uint16_t c, int &r, int &g, int &b) {
  r = ((c >> 11) & 0x1F) << 3; // 5 bits de rojo desplazados a 8 bits
  g = ((c >> 5)  & 0x3F) << 2; // 6 bits de verde desplazados a 8 bits
  b = (c & 0x1F)         << 3; // 5 bits de azul desplazados a 8 bits
}

// Determina si un píxel pertenece a la cinta roja según el filtro configurado
inline bool esRojo(uint16_t color, int baseRojezFila) {
  int r, g, b;
  extraerRGB(color, r, g, b);       // Obtiene componentes R, G y B del píxel
  int maxGB = max(g, b);            // Mayor valor entre verde y azul
  int dom = r - maxGB;              // Dominancia del rojo sobre verde y azul
  int rz = r - ((g + b) >> 1);      // Índice de rojez frente al promedio de G y B

#if FILTRO_NUEVO
  // Filtro relativo: exige dominancia, rojez mínima y superación del nivel base de la fila
  bool ok = (r >= R_ROJO_MIN) &&
            (dom >= DIF_ROJO_REL) &&
            (rz >= RZ_MIN) &&
            (rz >= baseRojezFila + DELTA_ROJEZ) &&
            (g * 100 <= r * G_MAX_ROJEZ) &&
            (b * 100 <= r * B_MAX_ROJEZ);
#else
  // Filtro absoluto: evalúa umbrales fijos o proporción relativa con maxGB
  bool ok = (r >= R_ROJO_MIN) &&
            (dom >= DIF_ROJO_MIN) &&
            (((g <= G_MAX_ROJO) && (b <= B_MAX_ROJEZ_ABS)) || (maxGB * 100 <= r * REL_ROJO_PORC));
#endif

#if DEBUG
  if (ok) { dbgR += r; dbgG += g; dbgB += b; dbgN++; } // Acumula estadísticas de píxeles aceptados
#endif
  return ok;
}

// Determina si un píxel corresponde a cinta amarilla
inline bool esAmarillo(uint16_t color) {
  int r, g, b;
  extraerRGB(color, r, g, b);
#if FILTRO_NUEVO
  int mx = max(r, g);
  int mn = min(r, g);
  bool ok = (mx >= V_MIN) && ((mn - b) >= DIF_MIN) && (b * 100 <= mn * B_MAX_PORC)
            && (r * 100 >= g * R_MIN_N) && (g * 100 >= r * G_MIN_N);
#else
  bool ok = (g >= 150 && g <= 225) && (g > (r + 12)) && (g > (b + 25)) && (b < 90)
            && (r * 100 >= g * R_MIN_PORC);
#endif
#if DEBUG
  if (ok) { dbgR += r; dbgG += g; dbgB += b; dbgN++; }
#endif
  return ok;
}

// Calcula la luminancia aproximada de un píxel RGB565
inline int lum(uint16_t c) {
  int r, g, b;
  extraerRGB(c, r, g, b);
  return (r * 77 + g * 150 + b * 29) >> 8; // Ponderación perceptual estándar en escala 0..255
}

#if COLOR_CINTA == 2
// Detecta si hay un valle oscuro (cinta negra) respecto a sus vecinos a distancia V
inline bool cresta(const uint16_t *fila, int x, int V) {
  if (x < V || x >= ANCHO - V) return false;
  int y0 = lum(fila[x]);
  int bg = min(lum(fila[x - V]), lum(fila[x + V]));
  return (bg >= BG_MIN) && (y0 * 100 <= bg * NEGRO_PORC);
}
// Evalúa línea negra usando dos ventanas de contraste local
inline bool esLinea(const uint16_t *fila, int x, int baseRojezFila) {
  (void)baseRojezFila;
  return cresta(fila, x, VENTANA_1) || cresta(fila, x, VENTANA_2);
}
#elif COLOR_CINTA == 1
// Calcula el promedio de rojez en la fila para compensar cambios de iluminación
int calcularBaseRojez(const uint16_t *fila) {
  long suma = 0;
  int cnt = 0;
  for (int x = 8; x < ANCHO - 8; x += 2) {
    int r, g, b;
    extraerRGB(fila[x], r, g, b);
    suma += r - ((g + b) >> 1);
    cnt++;
  }
  return (cnt > 0) ? (int)(suma / cnt) : 0;
}

// Evalúa línea roja pasando la base de rojez calculada para esa fila
inline bool esLinea(const uint16_t *fila, int x, int baseRojezFila) {
  return esRojo(fila[x], baseRojezFila);
}
#else
// Evalúa línea amarilla
inline bool esLinea(const uint16_t *fila, int x, int baseRojezFila) {
  (void)baseRojezFila;
  return esAmarillo(fila[x]);
}
#endif

// Valida el ancho de un segmento detectado y guarda su centro (xc) y ancho (w)
inline void cerrarSegmento(int inicio, int ultimo, int *xc, int *w, int &n, int maxN) {
  int ancho = ultimo - inicio + 1;
  if (ancho > anchoMaxVisto) anchoMaxVisto = ancho;
#if COLOR_CINTA == 2
  const int anchoMin = ANCHO_MIN_NEGRO, anchoMax = ANCHO_MAX_NEGRO;
#else
  const int anchoMin = ANCHO_MIN_LINEA, anchoMax = ANCHO_MAX_LINEA;
#endif
  if (ancho >= anchoMin && ancho <= anchoMax && n < maxN) {
    xc[n] = (inicio + ultimo) / 2; // Centro horizontal del segmento en píxeles
    w[n] = ancho;                  // Ancho del segmento en píxeles
    n++;
  }
}

// Recorre una fila horizontal y extrae todos los segmentos válidos de cinta
int buscarSegmentos(const uint16_t *fila, int *xc, int *w, int maxN) {
  int n = 0;
  int baseRojezFila = 0;
#if COLOR_CINTA == 1
  baseRojezFila = calcularBaseRojez(fila); // Base cromática de la fila actual
#endif
  int inicio = -1, ultimo = -1;
  for (int x = 0; x < ANCHO; x++) {
    if (esLinea(fila, x, baseRojezFila)) {
      if (inicio < 0) inicio = x; // Inicia nuevo segmento
      ultimo = x;                 // Extiende el segmento actual
    } else if (inicio >= 0 && (x - ultimo) > HUECO_MAX) {
      // Cierra el segmento si el hueco sin detección supera HUECO_MAX
      cerrarSegmento(inicio, ultimo, xc, w, n, maxN);
      inicio = -1;
    }
  }
  if (inicio >= 0) cerrarSegmento(inicio, ultimo, xc, w, n, maxN); // Cierra segmento pendiente al final de fila
  return n;
}

// Conecta el ESP32-S3 a la red Wi-Fi para poder enviar telemetría UDP
void iniciarWiFiUDP() {
#if ENVIAR_MAPA_UDP
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // Desactiva ahorro de energía Wi-Fi para menor latencia
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 7000) {
    delay(200);
  }
#endif
}

// Construye y transmite por UDP un mapa ASCII de detección junto con las métricas del cuadro
void enviarMapaUDP(const uint16_t *pixels, int salida, bool valido, const char *motivo,
                   int nv, int filasDos, float residuo, float pendiente, float centro) {
#if ENVIAR_MAPA_UDP
  if (WiFi.status() != WL_CONNECTED) return;                  // No envía si no hay conexión Wi-Fi
  if ((millis() - ultimoEnvioUDP) < INTERVALO_UDP_MS) return; // Respeta intervalo mínimo entre paquetes
  ultimoEnvioUDP = millis();

  // Muestreo: cada 2 px en X (80 cols) y cada FILA_PASO en Y
  char linea[ANCHO / 2 + 4];
  String payload;
  payload.reserve(2400);

  // Encabezado con estado de validación, consigna de salida y métricas de regresión
  payload += "=== MAPA ESP32-S3 ===\n";
  payload += "valido=";
  payload += (valido ? "SI" : "NO");
  payload += " | salida=";
  payload += String(salida);
  payload += " | centroX=";
  payload += String(centro, 1);
  payload += " | filas=";
  payload += String(nv);
  payload += " | dos=";
  payload += String(filasDos);
  payload += " | resid=";
  payload += String(residuo, 1);
  payload += " | pend=";
  payload += String(pendiente, 2);
  payload += " | motivo=";
  payload += String(motivo);
  payload += "\n";

  int colCentro = constrain((int)roundf(centro / 2.0f), 0, (ANCHO / 2) - 1); // Columna del centro estimado

  // Genera cada fila del mapa ('#' = línea detectada, '.' = fondo, 'X'/'|' = marca de centro)
  for (int y = FILA_INICIO; y <= FILA_FIN; y += FILA_PASO) {
    const uint16_t *filaPtr = pixels + y * ANCHO;
    int baseRojezFila = 0;
#if COLOR_CINTA == 1
    baseRojezFila = calcularBaseRojez(filaPtr);
#endif
    int idxCol = 0;
    for (int x = 0; x < ANCHO; x += 2) {
      bool det = esLinea(filaPtr, x, baseRojezFila) ||
                 ((x + 1 < ANCHO) && esLinea(filaPtr, x + 1, baseRojezFila));
      char ch = det ? '#' : '.';
      if (valido && idxCol == colCentro) {
        ch = det ? 'X' : '|';
      }
      linea[idxCol++] = ch;
    }
    linea[idxCol] = '\0';
    payload += "y";
    if (y < 100) payload += "0";
    if (y < 10)  payload += "0";
    payload += String(y) + ":" + String(linea) + "\n";
  }
  payload += "=== FIN ===\n";

  // Envía el paquete UDP completo a la IP y puerto configurados
  udp.beginPacket(PC_IP, UDP_PORT);
  udp.write((const uint8_t*)payload.c_str(), payload.length());
  udp.endPacket();
#else
  (void)pixels; (void)salida; (void)valido; (void)motivo;
  (void)nv; (void)filasDos; (void)residuo; (void)pendiente; (void)centro;
#endif
}

// Configura CPU, enlace UART hacia Arduino, Wi-Fi UDP y parámetros del sensor de cámara
void setup() {
#if DEBUG
  Serial.begin(115200); // Consola USB para depuración local
#endif
  setCpuFrequencyMhz(160); // Fija la frecuencia del ESP32-S3 a 160 MHz
  Serial1.begin(9600, SERIAL_8N1, RX_PIN_ESP, TX_PIN_ESP); // Inicia UART a 9600 baudios hacia Arduino Uno
  delay(500);
  Serial1.println("-1"); // Envía estado inicial de "sin pista"

  iniciarWiFiUDP(); // Intenta conectar a Wi-Fi para telemetría UDP

  for (int i = 0; i < N_FILAS; i++) anchoFila[i] = ANCHO_PISTA_INICIAL; // Inicializa anchos por fila

  // Estructura de configuración del controlador de cámara
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // Frecuencia XCLK de 20 MHz
  config.frame_size = FRAMESIZE_QQVGA; // 160x120 píxeles
  config.pixel_format = PIXFORMAT_RGB565; // Formato de color directo en 16 bits
  config.grab_mode = CAMERA_GRAB_LATEST; // Toma siempre el cuadro más reciente
  config.jpeg_quality = 12;
  config.fb_count = 1;

  // Intenta ubicar el framebuffer en DRAM; si no es posible, recurre a PSRAM
  config.fb_location = CAMERA_FB_IN_DRAM;
  if (esp_camera_init(&config) != ESP_OK) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
    camaraLista = (esp_camera_init(&config) == ESP_OK);
  } else {
    camaraLista = true;
  }

  // Aplica orientación e imagen/color al sensor si la cámara quedó lista
  if (camaraLista) {
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
#if VOLTEAR_VERTICAL_CAM
      sensor->set_vflip(sensor, 1);
#endif
#if VOLTEAR_HORIZONTAL_CAM
      sensor->set_hmirror(sensor, 1);
#endif
#if AJUSTAR_CAMARA
      sensor->set_saturation(sensor, 2);
      sensor->set_ae_level(sensor, -1);
      sensor->set_contrast(sensor, 1);
      sensor->set_whitebal(sensor, 1);
      sensor->set_awb_gain(sensor, 1);
      sensor->set_exposure_ctrl(sensor, 1);
      sensor->set_gain_ctrl(sensor, 1);
#endif
    }
  }
}

// Bucle principal: captura cuadro, detecta líneas, calcula centro por regresión y envía por UART
void loop() {
  if (!camaraLista) {
    Serial1.println("-1"); // Si la cámara no está lista, reporta sin pista
    delay(100);
    return;
  }

  camera_fb_t *fb = esp_camera_fb_get(); // Captura un fotograma desde el sensor
  if (!fb) {
    Serial1.println("-1"); // Si falla la captura, notifica "-1"
    delay(25);
    return;
  }

  uint16_t *pixels = (uint16_t *)fb->buf; // Puntero a los píxeles RGB565 del cuadro
#if SWAP_BYTES_RGB565
  // Corrige el orden de bytes de cada píxel para interpretar bien R, G y B
  for (int i = 0; i < ANCHO * ALTO; i++) pixels[i] = (pixels[i] >> 8) | (pixels[i] << 8);
#endif
  anchoMaxVisto = 0;
  dbgR = dbgG = dbgB = dbgN = 0;

  // Arreglos para almacenar coordenadas (y, centro x), semiancho normalizado y filas válidas
  float ys[N_FILAS], cs[N_FILAS], mitNorm[N_FILAS];
  int fila[N_FILAS];
  int nv = 0, filasDos = 0;

  // Recorre las filas horizontales definidas para detectar pares o líneas individuales
  for (int i = 0; i < N_FILAS; i++) {
    int y = FILA_INICIO + i * FILA_PASO;
    float escY = factorFila(y);
    int xc[8], w[8];
    int n = buscarSegmentos(pixels + y * ANCHO, xc, w, 8); // Busca segmentos de cinta en la fila y
    if (n == 0) continue; // Si no hay segmentos en esta fila, pasa a la siguiente

    // Estima el centro de referencia esperado en esta fila usando memoria y pendiente previa
    float centroRefFila = centroPrevio;
    if (framesSinLinea < FRAMES_SIGUIENDO) {
      centroRefFila = constrain(centroPrevio + pendientePrevia * ((float)y - 60.0f), 0.0f, (float)ANCHO);
    }

    bool usoPar = false;
    // Si hay 2 o más segmentos, busca el mejor par (izquierda/derecha) dentro de tolerancias
    if (n >= 2) {
      float esperado = max(12.0f, (2.0f * anchoFila[i]) * escY);
      float mejor = 1e9;
      int pa = -1, pb = -1;

      for (int p = 0; p < n; p++) {
        for (int q = p + 1; q < n; q++) {
          float sep = (float)(xc[q] - xc[p]);
          if (sep < (float)SEPARACION_MIN || sep > (float)SEPARACION_MAX) continue;
          float midPQ = (xc[p] + xc[q]) * 0.5f;
          float err = 0.65f * fabs(sep - esperado) + 1.15f * fabs(midPQ - centroRefFila);
          if (err < mejor) {
            mejor = err;
            pa = p;
            pb = q;
          }
        }
      }

      if (pa >= 0) {
        float sepElegida = (float)(xc[pb] - xc[pa]);
        float midElegido = (xc[pa] + xc[pb]) * 0.5f;
        bool dentroTolerancia = fabs(sepElegida - esperado) <= max(18.0f, esperado * TOL_SEPARACION);
        bool cercaDeReferencia = fabs(midElegido - centroRefFila) <= 45.0f;

        if (dentroTolerancia && cercaDeReferencia) {
          ys[nv] = (float)y;
          cs[nv] = midElegido;
          mitNorm[nv] = sepElegida * 0.5f / escY;
          fila[nv] = i;
          nv++;
          filasDos++;
          usoPar = true;
        }
      }
    }

    // Si no se validó un par de líneas, toma el segmento individual más cercano a la referencia
    if (!usoPar) {
      int m = 0;
      float mejorDist = fabs((float)xc[0] - centroRefFila);
      for (int j = 1; j < n; j++) {
        float d = fabs((float)xc[j] - centroRefFila);
        if (d < mejorDist) { mejorDist = d; m = j; }
      }

      ys[nv] = (float)y;
      cs[nv] = (float)xc[m];
      mitNorm[nv] = 0;
      fila[nv] = i;
      nv++;
    }
  }

  // Variables para el ajuste por regresión lineal y validación de la trayectoria estimada
  bool valido = false;
  bool esSalto = false;
  const char *motivo = "ok";
  float centro = ANCHO / 2.0f;
  float pendiente = 0, residuo = 0;

  if (nv < MIN_FILAS) {
    motivo = "pocas filas"; // Insuficientes filas detectadas para ajustar una recta confiable
  } else {
    // Calcula sumatorias para regresión lineal por mínimos cuadrados: x = pendiente * y + b
    float sy = 0, sx = 0, syy = 0, syx = 0;
    for (int i = 0; i < nv; i++) {
      sy += ys[i];
      sx += cs[i];
      syy += ys[i] * ys[i];
      syx += ys[i] * cs[i];
    }
    float den = nv * syy - sy * sy;
    pendiente = (den != 0) ? (nv * syx - sy * sx) / den : 0;
    float b = (sx - pendiente * sy) / nv;

    // Calcula el residuo cuadrático medio respecto a la recta ajustada
    float sumaRes = 0;
    for (int i = 0; i < nv; i++) {
      float e = cs[i] - (pendiente * ys[i] + b);
      sumaRes += e * e;
    }
    residuo = sqrt(sumaRes / nv);

    bool siguiendo = (framesSinLinea < FRAMES_SIGUIENDO);

    // Filtra ajustes con pendiente extrema, alta dispersión o falta de líneas iniciales
    if (fabs(pendiente) > PENDIENTE_MAX) {
      motivo = "pendiente";
    } else if (residuo > RESIDUO_MAX) {
      motivo = "dispersion";
    } else if (!siguiendo && filasDos < MIN_FILAS_DOS && nv < MIN_FILAS + 2) {
      motivo = "faltan lineas";
    } else {
      // Proyecta el centro en horizonte lejano y cercano y aplica ponderación
      float cLejos = pendiente * Y_LEJOS + b;
      float cCerca = pendiente * Y_CERCA + b;
      centro = constrain(PESO_LEJOS * cLejos + (1.0f - PESO_LEJOS) * cCerca, 0.0f, (float)ANCHO);

      // Si hay un salto grande respecto al centro previo, exige confirmación en varios cuadros
      if (siguiendo && fabs(centro - centroPrevio) > SALTO_MAX) {
        esSalto = true;
        candidatosSalto++;
        if (candidatosSalto >= FRAMES_CONFIRMAR) { valido = true; candidatosSalto = 0; }
        else motivo = "salto";
      } else {
        valido = true;
      }
    }
  }
  if (!esSalto) candidatosSalto = 0;

  // Convierte el centro a escala 0..100 (o -1 si no es válido) y lo envía al Arduino Uno
  int salida = -1;
  if (valido) {
    // Actualiza suavemente el ancho aprendido en las filas donde se detectó par
    for (int k = 0; k < nv; k++) {
      if (mitNorm[k] >= 4.0f && mitNorm[k] <= 60.0f) {
        anchoFila[fila[k]] = anchoFila[fila[k]] * 0.9f + mitNorm[k] * 0.1f;
      }
    }
    framesSinLinea = 0;
    centroPrevio = centro;
    pendientePrevia = pendientePrevia * 0.6f + pendiente * 0.4f;

    float medio = ANCHO * 0.5f;
    float est = medio + (centro - medio) * GANANCIA_GIRO; // Aplica ganancia alrededor del centro
    salida = constrain((int)roundf((est * 100.0f) / (float)ANCHO), 0, 100); // Normaliza a 0..100
    Serial1.println(salida); // Transmite consigna por UART al Arduino Uno
  } else {
    Serial1.println("-1"); // Notifica pérdida de referencia válida
    if (framesSinLinea < 1000) framesSinLinea++;
    // Tras 30 cuadros sin línea, restablece el centro y la pendiente de referencia al centro
    if (framesSinLinea > 30) {
      centroPrevio = ANCHO / 2.0f;
      pendientePrevia = 0.0f;
    }
  }

  enviarMapaUDP(pixels, salida, valido, motivo, nv, filasDos, residuo, pendiente, centro); // Envía telemetría UDP

#if DEBUG
  Serial.printf("filas=%d dos=%d resid=%.1f pend=%.2f anchoMax=%d px=%ld -> %s\n",
                nv, filasDos, residuo, pendiente, anchoMaxVisto, dbgN, motivo);
#endif

  esp_camera_fb_return(fb); // Libera el búfer del cuadro para permitir la siguiente captura
}
