
/*
  RECEPTOR ECG
  Arduino UNO + OLED SSD1306 128x64

  Recibe muestras ECG y BPM por UART.

  RX (D0) <- TX (D1) del emisor
  GND     -> GND del emisor

  OLED:
  SDA -> A4
  SCL -> A5
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =====================================================
// OLED
// =====================================================

#define ANCHO 128
#define ALTO 64

#define Y_PLOT_TOP 16
#define Y_PLOT_ALTO (ALTO - Y_PLOT_TOP)

Adafruit_SSD1306 display(ANCHO, ALTO, &Wire, -1);

// =====================================================
// VISUALIZACION ECG
// =====================================================

// Envolventes para escala vertical
const float TAU_ENV_S = 3.0;
const float A_ENV = 1.0 / (TAU_ENV_S * 250.0);

float hi = 0;
float lo = 0;

bool primeraEnvolvente = true;

// Promedio de muestras por columna
const uint8_t MUESTRAS_POR_PX = 6;

uint32_t acum = 0;
uint8_t cnt = 0;

// Barrido horizontal
const uint8_t COLS_POR_REFRESCO = 4;
const uint8_t GAP = 6;

int xCol = 0;
int yPrev = -1;

uint8_t colsDesdeRefresco = 0;

// =====================================================
// RECEPCION SERIAL
// =====================================================

uint16_t bpm = 0;

uint8_t bytePrimero = 0;
uint8_t bpmByte1 = 0;

uint32_t muestrasRecibidas = 0;

enum EstadoRX {
  ESPERA_MUESTRA,
  ESPERA_SEGUNDO_BYTE,
  ESPERA_BPM_BYTE1,
  ESPERA_BPM_BYTE2
};

EstadoRX estadoRX = ESPERA_MUESTRA;

// =====================================================
// REFRESCAR PANTALLA
// =====================================================

void refrescarPantalla() {

  display.fillRect(
    0, 0,
    ANCHO, Y_PLOT_TOP,
    SSD1306_BLACK
  );

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0, 0);

  display.print(F("FC:"));

  if (bpm > 0) {

    display.print(bpm);

    display.setTextSize(1);
    display.print(F(" BPM"));

  } else {

    display.print(F("--"));
  }

  display.display();
}

// =====================================================
// DIBUJAR COLUMNA ECG
// =====================================================

void dibujarColumna(
  uint16_t valor,
  float medio,
  float rango
) {

  if (rango < 40) {
    rango = 40;
  }

  int yCentro = (Y_PLOT_TOP + ALTO) / 2;

  int y = yCentro -
    (int)((valor - medio) *
    (Y_PLOT_ALTO - 6) / rango);

  y = constrain(y, Y_PLOT_TOP, ALTO - 1);

  // Borrar columna actual y las siguientes
  display.fillRect(
    xCol,
    Y_PLOT_TOP,
    GAP,
    Y_PLOT_ALTO,
    SSD1306_BLACK
  );

  if (yPrev >= 0) {

    display.drawLine(
      xCol - 1,
      yPrev,
      xCol,
      y,
      SSD1306_WHITE
    );

  } else {

    display.drawPixel(xCol, y, SSD1306_WHITE);
  }

  yPrev = y;

  // Avanzar barrido
  if (++xCol >= ANCHO) {

    xCol = 0;
    yPrev = -1;
  }

  // Refrescar cada cuatro columnas
  if (++colsDesdeRefresco >= COLS_POR_REFRESCO) {

    colsDesdeRefresco = 0;

    refrescarPantalla();
  }
}

// =====================================================
// PROCESAR MUESTRA ECG
// =====================================================

void procesarMuestra(uint16_t valor) {

  muestrasRecibidas++;

  // Actualizar envolventes
  if (primeraEnvolvente) {

    hi = valor;
    lo = valor;

    primeraEnvolvente = false;
  }

  if (valor > hi) {
    hi = valor;
  } else {
    hi += (valor - hi) * A_ENV;
  }

  if (valor < lo) {
    lo = valor;
  } else {
    lo += (valor - lo) * A_ENV;
  }

  float rango = hi - lo;
  float medio = 0.5 * (hi + lo);

  // Promediar muestras
  acum += valor;

  if (++cnt >= MUESTRAS_POR_PX) {

    uint16_t promedio = acum / cnt;

    dibujarColumna(
      promedio,
      medio,
      rango
    );

    acum = 0;
    cnt = 0;
  }
}

// =====================================================
// DECODIFICAR MENSAJES
// =====================================================

void recibirByte(uint8_t dato) {

  // Identificador reservado para BPM.
  if (dato == 0xFF) {

    estadoRX = ESPERA_BPM_BYTE1;

    return;
  }

  switch (estadoRX) {

    case ESPERA_MUESTRA:

      if (dato < 128) {

        bytePrimero = dato;

        estadoRX = ESPERA_SEGUNDO_BYTE;
      }

      break;

    case ESPERA_SEGUNDO_BYTE:

      if (dato >= 128 && dato <= 135) {

        uint16_t valor =
          bytePrimero |
          ((uint16_t)(dato & 0x07) << 7);

        procesarMuestra(valor);
      }

      estadoRX = ESPERA_MUESTRA;

      break;

    case ESPERA_BPM_BYTE1:

      if (dato < 128) {

        bpmByte1 = dato;

        estadoRX = ESPERA_BPM_BYTE2;

      } else {

        estadoRX = ESPERA_MUESTRA;
      }

      break;

    case ESPERA_BPM_BYTE2:

      if (dato < 128) {

        bpm = bpmByte1 |
              ((uint16_t)dato << 7);
      }

      estadoRX = ESPERA_MUESTRA;

      break;
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  if (!display.begin(
        SSD1306_SWITCHCAPVCC,
        0x3C
      )) {

    while (true) {}
  }

  display.clearDisplay();

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 25);

  display.println(F("Esperando ECG..."));

  display.display();
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  while (Serial.available() > 0) {

    uint8_t dato = Serial.read();

    recibirByte(dato);
  }
}
