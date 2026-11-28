// ECG casero - Paso 3: senial y FC en pantalla OLED 0.96" (SSD1306, 128x64, I2C)
// Arduino UNO. Senial acondicionada en A0. OLED: SDA -> A4, SCL -> A5, VCC -> 5 V, GND.
//
// Librerias (Library Manager): "Adafruit SSD1306" y "Adafruit GFX Library".
//
// Arquitectura:
//   - ISR de Timer1 a 250 Hz exactos: lee A0 y deja la muestra en un buffer circular.
//   - loop(): saca muestras del buffer, detecta latidos, arma las columnas del trazo
//     y redibuja la pantalla. Redibujar bloquea ~26 ms, pero la ISR sigue muestreando.

#define SSD1306_NO_SPLASH
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- Adquisicion ----------------
const uint8_t  PIN_ECG = A0;
const uint16_t FS_HZ   = 250;                 // frecuencia de muestreo [Hz]

const uint8_t  RING_N = 64;                   // potencia de 2: 64 muestras = 256 ms
volatile uint16_t ring[RING_N];
volatile uint8_t  ringHead = 0;               // lo escribe la ISR
volatile uint8_t  ringTail = 0;               // lo escribe loop()
volatile uint8_t  overruns = 0;               // muestras perdidas por buffer lleno

// ---------------- Conversion a unidades fisicas ----------------
const float GANANCIA      = 5.0 + 200000.0 / 220.0;          // INA122 con R3 = 220 ohm (~914)
const float MV_POR_CUENTA = (5000.0 / 1024.0) / GANANCIA;    // mV en los electrodos por cuenta

// ---------------- Linea de base ----------------
const float ALPHA_BASE = 0.01;                // tau = Ts/alpha = 0.4 s -> fc ~ 0.4 Hz

// ---------------- Umbral adaptativo ----------------
const uint16_t BLOQUE_MUESTRAS = 2 * FS_HZ;   // 2 s
const float    K_UMBRAL        = 0.70;        // umbral = min + K * (max - min)
const int      RANGO_MIN       = 40;          // cuentas; por debajo = "no hay ECG"

// ---------------- Deteccion y FC ----------------
const uint16_t WARMUP_MUESTRAS      = 4 * FS_HZ;
const uint16_t REFRACTARIO_MUESTRAS = 300UL * FS_HZ / 1000;   // 300 ms
const uint16_t RR_MAX_MS            = 2000;
const uint8_t  N_PROM               = 5;       // mediana de los ultimos 5 RR
const float    ATIPICO_PCT          = 0.20;

// ---------------- Pantalla ----------------
const uint8_t  OLED_W = 128, OLED_H = 64;
const uint8_t  OLED_ADDR = 0x3C;               // algunos modulos usan 0x3D
const uint8_t  COLS = 128;                     // una columna por pixel (potencia de 2)
const uint8_t  PLOT_Y0 = 16;                   // filas 0..15: texto; 16..63: trazo
const uint8_t  PLOT_H  = 48;
const uint8_t  Y_CENTRO   = PLOT_Y0 + PLOT_H / 2;   // fila 40 = linea de base
const uint8_t  ALTO_MEDIO = 22;                // pixeles hacia arriba/abajo desde la base
const uint8_t  DECIM_DISP = 5;                 // 5 muestras -> 1 columna (20 ms/columna)
const uint8_t  GAP_COLS   = 4;                 // hueco del barrido (80 ms)
const uint8_t  COLS_POR_FRAME = 2;             // redibujar cada 2 columnas = 25 fps
const float    AMP_MIN = 30, AMP_MAX = 250;    // limites de la escala [cuentas]
const float    MARGEN_ESC = 1.15;              // 15 % de margen sobre el pico
const uint16_t LATIDO_VISIBLE_MUESTRAS = 30;   // el corazoncito queda 120 ms

// ---------------- Depuracion por Serial ----------------
const bool SERIAL_LATIDOS = true;              // una linea por latido
const bool DEBUG_UMBRAL   = false;             // min/max/umbral por bloque
const bool DEBUG_TIEMPOS  = true;              // tiempo de display(), perdidas, escala

// Clock I2C a 400 kHz tambien despues de cada transferencia (no hay otro dispositivo)
Adafruit_SSD1306 display(OLED_W, OLED_H, &Wire, -1, 400000UL, 400000UL);

// ---------------- Estado ----------------
uint32_t nMuestra = 0;                         // contador de muestras = reloj del sistema

float    base = 0;
bool     baseInit = false;

int      bloqueMin = INT16_MAX, bloqueMax = INT16_MIN;
uint16_t cuentaBloque = 0;
int      umbral = INT16_MAX;
bool     umbralValido = false;

bool     estabaArriba = false;
bool     hayLatidoPrevio = false;
uint32_t nUltimoLatido = 0;

uint16_t rrBuf[N_PROM];
uint8_t  rrIdx = 0, rrCount = 0;
int      bpmMostrado = 0;                      // 0 = "---"

int      acumDisp = 0;
uint8_t  cuentaDisp = 0;
uint8_t  wave[COLS];                           // fila (y) de cada columna
uint8_t  colActual = 0;                        // proxima columna a escribir
uint8_t  columnasNuevas = 0;
float    ampEsc = 60;                          // cuentas que equivalen a ALTO_MEDIO pixeles
float    picoSweep = 0;
bool     reporteListo = false;
uint32_t tDisplayUs = 0;

// ============================================================
//  ISR de adquisicion: 250 Hz exactos (Timer1, CTC, prescaler 64)
// ============================================================
ISR(TIMER1_COMPA_vect) {
  uint8_t next = (ringHead + 1) & (RING_N - 1);
  if (next == ringTail) { overruns++; return; }   // buffer lleno: se pierde una muestra
  ring[ringHead] = analogRead(PIN_ECG);
  ringHead = next;
}

void iniciarTimer1() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10);    // CTC, prescaler 64 -> 250 kHz
  OCR1A  = (F_CPU / 64UL / FS_HZ) - 1;            // 250000/250 - 1 = 999
  TCNT1  = 0;
  TIMSK1 = _BV(OCIE1A);
  interrupts();
}

void setup() {
  Serial.begin(115200);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println(F("OLED no encontrada en 0x3C (probar 0x3D)"));
    for (;;) {}
  }
  display.clearDisplay();
  display.display();

  for (uint8_t i = 0; i < COLS; i++) wave[i] = Y_CENTRO;
  iniciarTimer1();
}

void loop() {
  // 1) Consumir todas las muestras pendientes
  while (ringTail != ringHead) {
    uint16_t valor = ring[ringTail];
    ringTail = (ringTail + 1) & (RING_N - 1);
    procesarMuestra(valor);
  }

  // 2) Redibujar cada COLS_POR_FRAME columnas nuevas
  if (columnasNuevas >= COLS_POR_FRAME) {
    columnasNuevas = 0;
    dibujar();

    if (reporteListo && DEBUG_TIEMPOS) {
      Serial.print(F("[oled] display()="));
      Serial.print(tDisplayUs / 1000.0, 1);
      Serial.print(F(" ms | perdidas="));
      Serial.print(overruns);
      Serial.print(F(" | esc=+-"));
      Serial.print(ampEsc * MV_POR_CUENTA, 2);
      Serial.println(F(" mV"));
    }
    reporteListo = false;
  }
}

// ============================================================
//  Procesamiento de cada muestra
// ============================================================
void procesarMuestra(uint16_t valor) {
  nMuestra++;

  // Senial sin linea de base
  if (!baseInit) { base = valor; baseInit = true; }
  float xf = valor - base;
  base += ALPHA_BASE * xf;
  int x = (int)xf;

  // Camino de deteccion: muestras sin promediar
  actualizarUmbral(x);
  detectarLatido(x);

  // Camino de visualizacion: promedio de DECIM_DISP muestras -> 1 columna
  acumDisp += x;
  if (++cuentaDisp >= DECIM_DISP) {
    agregarColumna(acumDisp / DECIM_DISP);
    acumDisp = 0;
    cuentaDisp = 0;
  }

  // Si pasan mas de 3 s sin latidos, no mostrar un bpm viejo
  if (bpmMostrado > 0 && (nMuestra - nUltimoLatido) > 3UL * FS_HZ) bpmMostrado = 0;
}

void actualizarUmbral(int x) {
  if (x < bloqueMin) bloqueMin = x;
  if (x > bloqueMax) bloqueMax = x;
  if (++cuentaBloque < BLOQUE_MUESTRAS) return;

  int rango = bloqueMax - bloqueMin;
  if (rango >= RANGO_MIN) {
    umbral = bloqueMin + (int)(K_UMBRAL * rango);
    umbralValido = true;
  } else {
    umbralValido = false;
    hayLatidoPrevio = false;
    rrCount = 0;
    rrIdx = 0;
    bpmMostrado = 0;
  }

  if (DEBUG_UMBRAL) {
    Serial.print(F("[bloque] min="));
    Serial.print(bloqueMin);
    Serial.print(F(" max="));
    Serial.print(bloqueMax);
    Serial.print(F(" umbral="));
    Serial.println(umbral);
  }

  bloqueMin = INT16_MAX;
  bloqueMax = INT16_MIN;
  cuentaBloque = 0;
}

void detectarLatido(int x) {
  bool arriba = (x >= umbral);
  bool flanco = arriba && !estabaArriba;
  estabaArriba = arriba;

  if (!umbralValido || nMuestra < WARMUP_MUESTRAS || !flanco) return;

  if (hayLatidoPrevio) {
    uint32_t rrMuestras = nMuestra - nUltimoLatido;
    if (rrMuestras < REFRACTARIO_MUESTRAS) return;     // doble disparo u onda T

    uint32_t rrMs = rrMuestras * 1000UL / FS_HZ;
    if (rrMs <= RR_MAX_MS) {
      bool atipico = false;
      if (rrCount >= 3) {
        float med = rrMediana();
        atipico = fabs((float)rrMs - med) > ATIPICO_PCT * med;
      }
      registrarRR((uint16_t)rrMs);

      // Se muestra FC solo con >= 3 intervalos, y redondeada: la resolucion
      // real es ~0.4 lpm, mostrar decimales seria falsa precision.
      if (rrCount >= 3) bpmMostrado = (int)(60000.0 / rrMediana() + 0.5);

      if (SERIAL_LATIDOS) {
        Serial.print(F("Latido | RR="));
        Serial.print(rrMs);
        Serial.print(F(" ms | FC="));
        Serial.print(60000.0 / rrMs, 1);
        Serial.print(F(" | med5="));
        Serial.print(60000.0 / rrMediana(), 1);
        Serial.print(F(" bpm"));
        if (atipico) Serial.print(F("  <- atipico"));
        Serial.println();
      }
    }
  }

  nUltimoLatido = nMuestra;
  hayLatidoPrevio = true;
}

void registrarRR(uint16_t rrMs) {
  rrBuf[rrIdx] = rrMs;
  rrIdx = (rrIdx + 1) % N_PROM;
  if (rrCount < N_PROM) rrCount++;
}

float rrMediana() {
  uint16_t t[N_PROM];
  for (uint8_t i = 0; i < rrCount; i++) t[i] = rrBuf[i];
  for (uint8_t i = 1; i < rrCount; i++) {
    uint16_t v = t[i];
    int8_t j = i - 1;
    while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
    t[j + 1] = v;
  }
  if (rrCount % 2) return t[rrCount / 2];
  return (t[rrCount / 2 - 1] + t[rrCount / 2]) / 2.0;
}

// ============================================================
//  Visualizacion
// ============================================================

// Convierte una muestra (sin base, promediada) en una fila de pantalla
// y reajusta la escala vertical al terminar cada barrido.
void agregarColumna(int xd) {
  float a = fabs((float)xd);
  if (a > picoSweep) picoSweep = a;

  int y = Y_CENTRO - (int)round(xd * (ALTO_MEDIO / ampEsc));
  wave[colActual] = constrain(y, PLOT_Y0 + 1, OLED_H - 1);
  colActual = (colActual + 1) & (COLS - 1);
  columnasNuevas++;

  if (colActual == 0) {                                   // fin de barrido (2.56 s)
    ampEsc = constrain(picoSweep * MARGEN_ESC, AMP_MIN, AMP_MAX);
    picoSweep = 0;
    reporteListo = true;
  }
}

// true si la columna esta dentro del hueco que precede al cursor de barrido
bool enHueco(uint8_t col) {
  return ((((int)col - (int)colActual) & (COLS - 1)) < GAP_COLS);
}

void dibujar() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // --- Cabecera (filas 0..15): FC, indicador de latido y escala ---
  display.setTextSize(2);
  display.setCursor(0, 0);
  if (bpmMostrado > 0) display.print(bpmMostrado);
  else                 display.print(F("---"));

  display.setTextSize(1);
  display.setCursor(40, 8);
  display.print(F("bpm"));

  if (hayLatidoPrevio && (nMuestra - nUltimoLatido) < LATIDO_VISIBLE_MUESTRAS) {
    display.fillCircle(68, 8, 4, SSD1306_WHITE);
  }

  display.setCursor(80, 4);
  display.print(F("+-"));
  display.print(ampEsc * MV_POR_CUENTA, 2);
  display.print(F("mV"));

  // --- Zona del trazo (filas 16..63) ---
  for (uint8_t xp = 0; xp < COLS; xp += 8) {              // linea de base punteada
    display.drawPixel(xp, Y_CENTRO, SSD1306_WHITE);
  }
  for (uint8_t i = 1; i < COLS; i++) {                    // trazo con barrido
    if (enHueco(i - 1) || enHueco(i)) continue;
    display.drawLine(i - 1, wave[i - 1], i, wave[i], SSD1306_WHITE);
  }

  if (nMuestra > WARMUP_MUESTRAS && !umbralValido) {
    display.setCursor(37, 36);
    display.print(F("SIN SENAL"));
  }

  uint32_t t0 = micros();
  display.display();                                      // envia el buffer por I2C
  tDisplayUs = micros() - t0;
}
