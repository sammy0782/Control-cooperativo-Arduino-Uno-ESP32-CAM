#include "esp_camera.h" // Controlador oficial de cámara para placas ESP32
#include <Arduino.h>      // Tipos y funciones base del entorno Arduino (Serial, delay, etc.)
#include <algorithm>    // Funciones estándar como std::max y std::min
#include <cmath>        // Funciones matemáticas como std::fabs
#include <vector>       // Contenedor dinámico std::vector para segmentos y candidatos

// ============================================================================
// 1. CONFIGURACION DE CAMARA SEGUN ESQUEMATICO (ESP32-S3-WROOM-1 + FPC 24P)
// ============================================================================
#define PWDN_GPIO_NUM     -1 // Sin pin de apagado por software
#define RESET_GPIO_NUM    -1 // Sin pin de reset dedicado
#define XCLK_GPIO_NUM     15 // Reloj maestro enviado al sensor de cámara
#define SIOD_GPIO_NUM     4  // Línea de datos SCCB/I2C para configurar el sensor
#define SIOC_GPIO_NUM     5  // Línea de reloj SCCB/I2C para configurar el sensor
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

// 1 = camara montada invertida 180 grados (vflip + hmirror activos)
// 0 = camara montada en orientacion normal
#define CAM_FLIP_180      1 // Invierte vertical y horizontalmente si la cámara está montada al revés

// ============================================================================
// 2. PARAMETROS DE DETECCION ROJA, ROI Y SEGUIMIENTO (CALIBRABLES)
// ============================================================================
struct RedFilterConfig {
  uint8_t redMin          = 50;    // R minimo para evitar rojos muy apagados/ruido
  uint8_t greenMax        = 90;    // G maximo permitido
  uint8_t blueMax         = 90;    // B maximo permitido
  int16_t minDominance    = 14;    // R - max(G, B) minimo para filtrar grises/reflejos
  int     minRunWidth     = 3;     // Ancho minimo en pixeles de un segmento valido
  int     maxGapBridge    = 1;     // Hueco de 1 px puenteable dentro de una franja
  bool    swapBytesRGB565 = true;  // Ajustar a false si R y B salen invertidos
};

struct RoiConfig {
  int yStart       = 20;      // Fila inicial (superior) de la región de interés (ROI)
  int yEnd         = 115;     // Fila final (inferior) de la región de interés (ROI)
  int yStep        = 4;       // Paso entre filas horizontales analizadas
  int xStepMap     = 2;       // Paso horizontal al imprimir el mapa ASCII en consola
  int xMarginLeft  = 6;       // Margen izquierdo para descartar ruido de orilla
  int xMarginRight = 6;       // Margen derecho para descartar ruido de orilla
};

struct Segment {
  int startX;      // Coordenada X inicial del segmento válido
  int endX;        // Coordenada X final del segmento válido
  int width;       // Ancho en píxeles del segmento
  float centerX;   // Posición horizontal central del segmento
};

struct LineTrackerState {
  bool active          = false;  // Indica si la línea está confirmada y activa
  float lastCenterX    = -1.0f;  // Última posición X filtrada conocida de la línea
  int missedFrames     = 0;      // Cuadros consecutivos sin detección válida
  int streakHits       = 0;      // Cuadros consecutivos con detección coincidente
  int maxHoldFrames    = 2;      // Retencion corta (max 2 frames) para no congelar estado
  int minConfirmRows   = 2;      // Filas minimas en el frame para activar desde cero
  float maxJumpPx      = 42.0f;  // Salto maximo permitido entre frames
};

RedFilterConfig cfg;        // Instancia con los parámetros del filtro rojo
RoiConfig roi;              // Instancia con la configuración de región y muestreo
LineTrackerState leftLine;  // Estado de seguimiento de la línea izquierda
LineTrackerState rightLine; // Estado de seguimiento de la línea derecha

// ============================================================================
// 3. LECTURA RGB DESDE PIXEL FORMAT (RGB565 o YUV422)
// ============================================================================
// Obtiene los componentes R, G y B de 8 bits del píxel (x, y) del framebuffer
static inline void getPixelRGB(const camera_fb_t* fb, int x, int y,
                               uint8_t& r, uint8_t& g, uint8_t& b) {
  int w = static_cast<int>(fb->width);
  int h = static_cast<int>(fb->height);
  if (x < 0 || x >= w || y < 0 || y >= h) { // Verifica límites de la imagen
    r = g = b = 0;
    return;
  }

  if (fb->format == PIXFORMAT_RGB565) {
    const uint16_t* buf = reinterpret_cast<const uint16_t*>(fb->buf);
    uint16_t px = buf[y * w + x];
    // Corrige endianness si es necesario y expande 5/6/5 bits a 8 bits por canal
    uint16_t val = cfg.swapBytesRGB565 ? static_cast<uint16_t>((px >> 8) | (px << 8)) : px;
    r = static_cast<uint8_t>(((val >> 11) & 0x1F) << 3);
    g = static_cast<uint8_t>(((val >> 5)  & 0x3F) << 2);
    b = static_cast<uint8_t>(( val        & 0x1F) << 3);
  } else {
    // Respaldo en escala de grises si el formato no es RGB565
    const uint8_t* buf = fb->buf;
    int idx = y * w + x;
    uint8_t lum = (idx < static_cast<int>(fb->len)) ? buf[idx] : 0;
    r = g = b = lum;
  }
}

// Calcula cuánto supera el canal rojo al mayor de verde y azul
static inline int16_t redDominance(uint8_t r, uint8_t g, uint8_t b) {
  return static_cast<int16_t>(r) - static_cast<int16_t>(std::max(g, b));
}

// Evalúa si un píxel cumple con los umbrales de cinta roja válida
static inline bool isRedPixel(uint8_t r, uint8_t g, uint8_t b, const RedFilterConfig& c) {
  if (r < c.redMin) return false;
  if (g > c.greenMax || b > c.blueMax) return false;
  return redDominance(r, g, b) >= c.minDominance;
}

// ============================================================================
// 4. MAPA ASCII DE DIAGNOSTICO EN MONITOR SERIAL
// ============================================================================
// Imprime un mapa visual en consola y muestra el píxel central para calibración
void printAsciiMap(const camera_fb_t* fb, const RoiConfig& rCfg, const RedFilterConfig& fCfg) {
  int fbW = static_cast<int>(fb->width);
  int xMin = std::max(0, rCfg.xMarginLeft);
  int xMax = std::min(fbW - 1, fbW - 1 - rCfg.xMarginRight);

  Serial.println("\n=== MAPA DE DETECCION (# = rojo valido, + = rojizo debil, . = fondo) ===");
  for (int y = rCfg.yStart; y <= rCfg.yEnd; y += rCfg.yStep) {
    Serial.printf("y=%3d |", y);
    for (int x = xMin; x <= xMax; x += rCfg.xStepMap) {
      uint8_t r, g, b;
      getPixelRGB(fb, x, y, r, g, b);
      if (isRedPixel(r, g, b, fCfg)) {
        Serial.print('#'); // Píxel aceptado como rojo válido
      } else if (r >= 40 && redDominance(r, g, b) >= 8) {
        Serial.print('+'); // Tendencia rojiza por debajo del umbral estricto
      } else {
        Serial.print('.'); // Fondo o píxel no rojo
      }
    }
    Serial.println("|");
  }

  // Muestra valores RGB y dominancia del centro de la imagen como referencia rápida
  int cx = fbW / 2;
  int cy = (rCfg.yStart + rCfg.yEnd) / 2;
  uint8_t cr, cg, cb;
  getPixelRGB(fb, cx, cy, cr, cg, cb);
  Serial.printf("Pixel centro (%d,%d): R=%u G=%u B=%u dom=%d | swap=%d | flip180=%d\n",
                cx, cy, cr, cg, cb, redDominance(cr, cg, cb),
                fCfg.swapBytesRGB565 ? 1 : 0, CAM_FLIP_180);
}

// ============================================================================
// 5. EXTRACCION DE SEGMENTOS POR FILA CON FILTRO DE ANCHO MINIMO
// ============================================================================
// Detecta franjas rojas en una fila y, si supera minRunWidth, devuelve sus centros y anchos
std::vector<Segment> extractRowSegments(const camera_fb_t* fb, int y,
                                        const RoiConfig& rCfg,
                                        const RedFilterConfig& fCfg) {
  int fbW = static_cast<int>(fb->width);
  std::vector<bool> mask(fbW, false); // Máscara binaria de píxeles rojos en la fila
  int xMin = std::max(0, rCfg.xMarginLeft);
  int xMax = std::min(fbW - 1, fbW - 1 - rCfg.xMarginRight);

  // Marca los píxeles rojos dentro de los márgenes horizontales
  for (int x = xMin; x <= xMax; ++x) {
    uint8_t r, g, b;
    getPixelRGB(fb, x, y, r, g, b);
    if (isRedPixel(r, g, b, fCfg)) {
      mask[x] = true;
    }
  }

  // Rellena huecos aislados de 1 píxel rodeados por detecciones válidas
  if (fCfg.maxGapBridge > 0) {
    for (int x = xMin + 1; x < xMax; ++x) {
      if (!mask[x] && mask[x - 1] && mask[x + 1]) {
        mask[x] = true;
      }
    }
  }

  // Agrupa píxeles contiguos en segmentos y filtra por ancho mínimo
  std::vector<Segment> segments;
  int x = xMin;
  while (x <= xMax) {
    if (!mask[x]) {
      ++x;
      continue;
    }
    int startX = x;
    while (x <= xMax && mask[x]) {
      ++x;
    }
    int endX = x - 1;
    int width = endX - startX + 1;

    if (width >= fCfg.minRunWidth) {
      Segment seg;
      seg.startX = startX;
      seg.endX = endX;
      seg.width = width;
      seg.centerX = 0.5f * static_cast<float>(startX + endX);
      segments.push_back(seg);
    }
  }
  return segments;
}

// ============================================================================
// 6. SEGUIMIENTO DE LINEA SIN ARRASTRAR ESTADOS OBSOLETOS
// ============================================================================
// Actualiza el estado de una línea (izquierda o derecha) evitando saltos o retenciones largas
void updateSingleTracker(LineTrackerState& state,
                         const std::vector<float>& candidateCenters,
                         float fallbackSeedX) {
  int hits = static_cast<int>(candidateCenters.size());

  // Si no hubo candidatos en el cuadro, incrementa fallos y desactiva tras maxHoldFrames
  if (hits == 0) {
    state.streakHits = 0;
    if (state.active) {
      state.missedFrames++;
      if (state.missedFrames > state.maxHoldFrames) {
        state.active = false;
        state.lastCenterX = -1.0f;
        state.missedFrames = 0;
      }
    }
    return;
  }

  // Busca el candidato más cercano a la posición previa o a la semilla inicial
  float refX = state.active ? state.lastCenterX : fallbackSeedX;
  int bestIdx = 0;
  float bestDist = std::fabs(candidateCenters[0] - refX);

  for (int i = 1; i < hits; ++i) {
    float d = std::fabs(candidateCenters[i] - refX);
    if (d < bestDist) {
      bestDist = d;
      bestIdx = i;
    }
  }

  // Rechaza saltos bruscos mayores a maxJumpPx cuando la línea ya está activa
  if (state.active && bestDist > state.maxJumpPx) {
    state.missedFrames++;
    if (state.missedFrames > state.maxHoldFrames) {
      state.active = false;
      state.lastCenterX = -1.0f;
      state.missedFrames = 0;
      state.streakHits = 0;
    }
    return;
  }

  float chosenX = candidateCenters[bestIdx];
  state.streakHits++;

  // Activa el rastreador si cumple con el mínimo de filas/confirmaciones; si ya está activo, suaviza
  if (!state.active) {
    if (hits >= state.minConfirmRows || state.streakHits >= state.minConfirmRows) {
      state.lastCenterX = chosenX;
      state.active = true;
      state.missedFrames = 0;
    }
  } else {
    state.lastCenterX = 0.65f * chosenX + 0.35f * state.lastCenterX;
    state.missedFrames = 0;
  }
}

// ============================================================================
// 7. INICIALIZACION DE CAMARA
// ============================================================================
// Configura el hardware de la cámara en resolución QQVGA RGB565 sobre PSRAM y aplica orientación
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size   = FRAMESIZE_QQVGA;
  config.pixel_format = PIXFORMAT_RGB565;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count     = 2;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Error al iniciar camara: 0x%x\n", err);
    return false;
  }

  // Ajusta balance de blancos, exposición y orientación del sensor
  sensor_t* s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
#if CAM_FLIP_180
    s->set_vflip(s, 1);
    s->set_hmirror(s, 1);
#else
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
#endif
  }
  return true;
}

// ============================================================================
// 8. SETUP Y LOOP PRINCIPAL
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  // Detiene la ejecución si la cámara no logra inicializarse
  if (!initCamera()) {
    while (true) {
      delay(1000);
    }
  }

  // Ajusta el rango vertical de la ROI según el alto real del cuadro capturado
  camera_fb_t* testFb = esp_camera_fb_get();
  if (testFb != nullptr) {
    int fbH = static_cast<int>(testFb->height);
    roi.yStart = std::max(0, fbH / 6);
    roi.yEnd   = std::min(fbH - 1, (fbH * 95) / 100);
    esp_camera_fb_return(testFb);
  }

  Serial.println("Deteccion de linea roja con filtro de retencion y curva inicializada.");
}

void loop() {
  camera_fb_t* fb = esp_camera_fb_get(); // Captura el último cuadro disponible
  if (!fb) {
    Serial.println("Error capturando frame.");
    delay(50);
    return;
  }

  printAsciiMap(fb, roi, cfg); // Imprime diagnóstico visual de la detección en el cuadro

  std::vector<float> leftCandidates;  // Centros candidatos para la línea izquierda
  std::vector<float> rightCandidates; // Centros candidatos para la línea derecha

  // Acumuladores para estimar el desplazamiento horizontal entre zona cercana y lejana
  float nearSumX = 0.0f;
  int nearCount = 0;
  float farSumX = 0.0f;
  int farCount = 0;

  int yMid = (roi.yStart + roi.yEnd) / 2;
  float midScreenX = 0.5f * static_cast<float>(fb->width);

  Serial.println("--- filas analizadas ---");
  for (int y = roi.yStart; y <= roi.yEnd; y += roi.yStep) {
    std::vector<Segment> segs = extractRowSegments(fb, y, roi, cfg);
    if (segs.empty()) continue;

    Serial.printf("y=%3d: ", y);
    float rowMeanX = 0.0f;
    for (const auto& seg : segs) {
      Serial.printf("[x=%.1f w=%d] ", seg.centerX, seg.width);
      rowMeanX += seg.centerX;

      // Divide candidatos entre izquierda y derecha usando el centro del corredor o el centro de imagen
      float splitX = (leftLine.active && rightLine.active)
                         ? 0.5f * (leftLine.lastCenterX + rightLine.lastCenterX)
                         : midScreenX;

      if (seg.centerX < splitX) {
        leftCandidates.push_back(seg.centerX);
      } else {
        rightCandidates.push_back(seg.centerX);
      }
    }
    rowMeanX /= static_cast<float>(segs.size());

    // Clasifica el promedio de la fila en región cercana o lejana para estimar curvatura
    if (y >= yMid) {
      nearSumX += rowMeanX;
      nearCount++;
    } else {
      farSumX += rowMeanX;
      farCount++;
    }
    Serial.println();
  }

  // Semillas por defecto en 25% y 75% del ancho cuando aún no hay línea activa
  float defaultLeftSeed  = fb->width * 0.25f;
  float defaultRightSeed = fb->width * 0.75f;

  updateSingleTracker(leftLine, leftCandidates, defaultLeftSeed);
  updateSingleTracker(rightLine, rightCandidates, defaultRightSeed);

  // Calcula curvatura aproximada (curveDx) a partir de la diferencia entre zona lejana y cercana
  float curveDx = 0.0f;
  if (nearCount > 0 && farCount > 0) {
    float nearAvg = nearSumX / static_cast<float>(nearCount);
    float farAvg  = farSumX / static_cast<float>(farCount);
    // Si flip180 esta activo, se conserva la coherencia horizontal ya espejada por hmirror
    curveDx = farAvg - nearAvg;
  }

  // Reporta el estado de seguimiento según la disponibilidad de ambas líneas o de una sola
  if (leftLine.active && rightLine.active) {
    float corridorCenter = 0.5f * (leftLine.lastCenterX + rightLine.lastCenterX);
    float sep = std::fabs(rightLine.lastCenterX - leftLine.lastCenterX);
    Serial.printf("ESTADO: OK | L=%.1f R=%.1f | centro=%.1f sep=%.1f | curva_dx=%.1f\n",
                  leftLine.lastCenterX, rightLine.lastCenterX, corridorCenter, sep, curveDx);
  } else if (leftLine.active) {
    Serial.printf("ESTADO: SOLO_IZQ | L=%.1f (perdidas R=%d) | curva_dx=%.1f\n",
                  leftLine.lastCenterX, rightLine.missedFrames, curveDx);
  } else if (rightLine.active) {
    Serial.printf("ESTADO: SOLO_DER | R=%.1f (perdidas L=%d) | curva_dx=%.1f\n",
                  rightLine.lastCenterX, leftLine.missedFrames, curveDx);
  } else {
    Serial.printf("ESTADO: SIN_LINEAS | curva_dx=%.1f\n", curveDx);
  }

  esp_camera_fb_return(fb); // Libera el framebuffer para permitir nuevas capturas
  delay(250);
}
```[cite: 87]

¿Te gustaría usar este código en algún apéndice o anexo técnico de tu documento, o prefieres resumirlo en un fragmento corto para el cuerpo principal?
