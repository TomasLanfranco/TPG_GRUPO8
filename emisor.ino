
/*
  EMISOR ECG
  Arduino UNO

  Adquiere ECG por A0 a 250 Hz.
  Calcula la frecuencia cardiaca.
  Transmite las muestras y el BPM por UART.

  TX (D1) -> RX (D0) del receptor
  GND     -> GND del receptor
*/

#define PIN_ECG A0
#define FS 250

// =====================================================
// BUFFER DE ADQUISICION
// =====================================================

#define BUF_N 32

volatile uint16_t buf[BUF_N];
volatile uint8_t head = 0;
volatile uint8_t tail = 0;

volatile uint16_t muestrasPerdidas = 0;

// =====================================================
// TIMER1: MUESTREO A 250 Hz
// =====================================================

ISR(TIMER1_COMPA_vect) {

  uint8_t siguiente = (head + 1) & (BUF_N - 1);

  if (siguiente == tail) {
    muestrasPerdidas++;
    return;
  }

  buf[head] = analogRead(PIN_ECG);
  head = siguiente;
}

void iniciarTimer1() {

  noInterrupts();

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  OCR1A = (F_CPU / 64UL / FS) - 1;

  TCCR1B = (1 << WGM12) |
           (1 << CS11) |
           (1 << CS10);

  TIMSK1 = (1 << OCIE1A);

  interrupts();
}

// =====================================================
// PARAMETROS DEL DETECTOR ECG
// =====================================================

// Linea de base
const float ALPHA_BASE = 0.01;

float base = 0;
bool baseInit = false;

// Umbral adaptativo
const uint16_t BLOQUE_MUESTRAS = 2 * FS;
const float K_UMBRAL = 0.70;
const int RANGO_MIN = 40;

int bloqueMin = INT16_MAX;
int bloqueMax = INT16_MIN;

uint16_t cuentaBloque = 0;

int umbral = INT16_MAX;
bool umbralValido = false;

// Deteccion de latidos
const uint16_t WARMUP_MUESTRAS = 4 * FS;

const uint16_t REFRACTARIO_MUESTRAS =
  300UL * FS / 1000;

const uint16_t RR_MAX_MS = 2000;

bool estabaArriba = false;
bool hayLatidoPrevio = false;

uint32_t nMuestra = 0;
uint32_t nUltimoLatido = 0;

// Frecuencia cardiaca
const uint8_t N_PROM = 5;

uint16_t rrBuf[N_PROM];

uint8_t rrIdx = 0;
uint8_t rrCount = 0;

uint16_t bpm = 0;

// Transmision periodica del BPM
uint32_t ultimaTransmisionBPM = 0;

// =====================================================
// MEDIANA DE RR
// =====================================================

void registrarRR(uint16_t rrMs) {

  rrBuf[rrIdx] = rrMs;

  rrIdx = (rrIdx + 1) % N_PROM;

  if (rrCount < N_PROM) {
    rrCount++;
  }
}

float rrMediana() {

  uint16_t t[N_PROM];

  for (uint8_t i = 0; i < rrCount; i++) {
    t[i] = rrBuf[i];
  }

  for (uint8_t i = 1; i < rrCount; i++) {

    uint16_t v = t[i];
    int8_t j = i - 1;

    while (j >= 0 && t[j] > v) {
      t[j + 1] = t[j];
      j--;
    }

    t[j + 1] = v;
  }

  if (rrCount % 2) {
    return t[rrCount / 2];
  }

  return (t[rrCount / 2 - 1] +
          t[rrCount / 2]) / 2.0;
}

// =====================================================
// ACTUALIZACION DEL UMBRAL
// =====================================================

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
    bpm = 0;
  }

  bloqueMin = INT16_MAX;
  bloqueMax = INT16_MIN;

  cuentaBloque = 0;
}

// =====================================================
// DETECCION DE LATIDOS
// =====================================================

void detectarLatido(int x) {

  bool arriba = (x >= umbral);

  bool flanco = arriba && !estabaArriba;

  estabaArriba = arriba;

  if (!umbralValido ||
      nMuestra < WARMUP_MUESTRAS ||
      !flanco) {
    return;
  }

  if (hayLatidoPrevio) {

    uint32_t rrMuestras = nMuestra - nUltimoLatido;

    if (rrMuestras < REFRACTARIO_MUESTRAS) {
      return;
    }

    uint32_t rrMs = rrMuestras * 1000UL / FS;

    if (rrMs <= RR_MAX_MS) {

      bool atipico = false;

      if (rrCount >= 3) {

        float med = rrMediana();

        atipico =
          fabs((float)rrMs - med) > 0.20 * med;
      }

      registrarRR((uint16_t)rrMs);

      bpm = (uint16_t)(
        60000.0 / rrMediana() + 0.5
      );

      Serial.print(F("RR="));
      Serial.print(rrMs);

      Serial.print(F(" ms | BPM="));
      Serial.print(bpm);

      if (atipico) {
        Serial.print(F(" | atipico"));
      }

      Serial.println();

    }
  }

  nUltimoLatido = nMuestra;
  hayLatidoPrevio = true;
}

// =====================================================
// PROCESAMIENTO DE ECG
// =====================================================

void procesarECG(uint16_t valor) {

  nMuestra++;

  if (!baseInit) {
    base = valor;
    baseInit = true;
  }

  float xf = valor - base;

  base += ALPHA_BASE * xf;

  int x = (int)xf;

  actualizarUmbral(x);
  detectarLatido(x);
}

// =====================================================
// TRANSMISION DE MUESTRAS ECG
// =====================================================

void transmitirMuestra(uint16_t valor) {

  // Primer byte: 7 bits menos significativos
  uint8_t byte1 = valor & 0x7F;

  // Segundo byte: 3 bits mas significativos
  // Los tres bits superiores quedan identificados
  // mediante el bit 7 activado.
  uint8_t byte2 = 0x80 | (valor >> 7);

  Serial.write(byte1);
  Serial.write(byte2);
}

// =====================================================
// TRANSMISION DE BPM
// =====================================================

void transmitirBPM() {

  // Identificador de mensaje BPM
  Serial.write((uint8_t)0xFF);

  // BPM dividido en dos bytes de 7 bits
  Serial.write((uint8_t)(bpm & 0x7F));
  Serial.write((uint8_t)((bpm >> 7) & 0x7F));
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  iniciarTimer1();
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  // Procesar y transmitir muestras pendientes
  while (tail != head) {

    uint16_t valor = buf[tail];

    tail = (tail + 1) & (BUF_N - 1);

    procesarECG(valor);

    transmitirMuestra(valor);
  }

  // Timeout: sin latidos durante 3 segundos
  if (bpm > 0 &&
      nMuestra - nUltimoLatido > 3UL * FS) {

    bpm = 0;
    rrCount = 0;
    rrIdx = 0;
  }

  // Transmitir BPM cada segundo
  if (millis() - ultimaTransmisionBPM >= 1000) {

    transmitirBPM();

    ultimaTransmisionBPM = millis();
  }
}
