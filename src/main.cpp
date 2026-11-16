#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <BluetoothSerial.h>

// ==========================================================
//  Megane endurance - Presion, temperatura de aceite y rpm
//  ESP32 + ADS1115 + PC817 -> RealDash CAN por Bluetooth
// ==========================================================

BluetoothSerial SerialBT;
Adafruit_ADS1115 ads;

// ---------- Pines ----------
const int PIN_SDA = 14;
const int PIN_SCL = 13;
const int PIN_RPM = 23;   // colector del PC817 (pull-up externa de 10k a 3V3)

// ---------- Reparto de canales del ADS1115 ----------
const int CH_REF5    = 0;  // A0 - referencia del rail de 5 V
const int CH_REF3V3  = 1;  // A1 - referencia del rail de 3,3 V
const int CH_NTC     = 2;  // A2 - sensor de temperatura
const int CH_PRESION = 3;  // A3 - sensor de presion

// ---------- Divisores (valores medidos con multimetro) ----------
const float DIV_PRESION = 0.68792;   // 2180 / (989 + 2180)
const float DIV_REF     = 0.5;       // 2,2k + 2,2k

// ---------- Sensor de presion ----------
const float PSI_FONDO   = 100.0;     // sensor de 100 psi
const float OFFSET_PSI  = 0.9;       // medido en banco: leia -0,9 psi en reposo

// ---------- NTC ----------
const float R_FIJA = 2200.0;
const float OFFSET_TEMP = 4.5;       // calibrado en agua hirviendo (Valdemoro, 98,0 C)
const int   NUM_PUNTOS = 14;
const float tablaR[NUM_PUNTOS] = {62320, 40340, 26650, 17950, 12320, 8610,
                                  6140, 4430, 3320, 2550, 1970, 1510, 1170, 900};
const float tablaT[NUM_PUNTOS] = {20, 30, 40, 50, 60, 70,
                                  80, 90, 100, 110, 120, 130, 140, 150};

// ==========================================================
//  RPM
// ==========================================================
// VERIFICADO EN EL COCHE: con este valor las rpm coinciden con el cuadro.
// Es la senal de tacometro que la ECU manda al cuadro (2 pulsos por vuelta
// de cigueñal -> 1 Hz = 30 rpm). No tocarlo salvo que el cuadro y RealDash
// dejen de coincidir: si RealDash marca alto, sube; si marca bajo, baja.
const float PULSOS_POR_VUELTA = 2.0;

// Regimen maximo creible. De aqui sale el antirrebote: cualquier pulso que
// llegue antes de lo que tardaria el motor a este regimen es ruido.
// OJO: si el antirrebote se come pulsos buenos, las rpm salen BAJAS.
// Para descartarlo, sube temporalmente este valor a 20000 y compara.
const float RPM_MAX = 8000.0;
const uint32_t RPM_ANTIRREBOTE_US =
    (uint32_t)(60000000.0 / (RPM_MAX * PULSOS_POR_VUELTA));
const uint32_t RPM_TIMEOUT_US = 500000;      // 0,5 s sin pulsos -> motor parado

// Un valor que se desvie mas de este porcentaje del actual se considera
// sospechoso y se descarta UNA vez. Si la siguiente lectura lo confirma,
// se acepta: asi el ruido suelto se filtra pero un cambio real solo
// cuesta una ventana de retardo.
const float RPM_DESVIO_MAX = 0.40;   // 40 %
const unsigned long RPM_VENTANA_MS = 200;

portMUX_TYPE muxRpm = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t ultimoPulso = 0;
volatile uint32_t periodoAcum = 0;
volatile uint16_t pulsosAcum  = 0;

void IRAM_ATTR contarPulso() {
  uint32_t ahora = micros();
  uint32_t delta = ahora - ultimoPulso;
  if (delta < RPM_ANTIRREBOTE_US) return;
  ultimoPulso = ahora;
  portENTER_CRITICAL_ISR(&muxRpm);
  periodoAcum += delta;
  pulsosAcum++;
  portEXIT_CRITICAL_ISR(&muxRpm);
}

float rpm = 0;

// ---------- Presion esperada segun regimen (K4M) ----------
// Rampa hasta ~4000 rpm y meseta en la valvula de descarga.
const float P_MESETA   = 3.9;      // bar, tope de la valvula
const float P_ORDENADA = 0.25;     // bar a 0 rpm (extrapolado)
const float P_PENDIENTE = 0.0009;  // bar por rpm

// ---------- Filtrado exponencial ----------
const float ALFA_PRESION = 0.25;   // rapido: la presion importa al instante
const float ALFA_TEMP    = 0.03;   // lento: la temperatura no salta
const float ALFA_RPM     = 0.35;   // ~570 ms de constante, como la aguja del cuadro

float presionFilt = 0;
float tempFilt    = 20;
float rpmFilt     = 0;
bool  primeraVuelta = true;
uint16_t contador = 0;

// ==========================================================
//  Conversion resistencia -> temperatura (interpolacion lineal)
// ==========================================================
float rATemperatura(float r) {
  if (r >= tablaR[0]) return tablaT[0];
  if (r <= tablaR[NUM_PUNTOS - 1]) return tablaT[NUM_PUNTOS - 1];

  for (int i = 0; i < NUM_PUNTOS - 1; i++) {
    if (r <= tablaR[i] && r >= tablaR[i + 1]) {
      return tablaT[i] + (tablaT[i + 1] - tablaT[i]) *
                         (r - tablaR[i]) / (tablaR[i + 1] - tablaR[i]);
    }
  }
  return -99;
}

// ==========================================================
//  Protocolo RealDash CAN (trama '44', 16 bytes)
// ==========================================================
void ponerInt16(byte* buf, int idx, int16_t v) {
  buf[idx]     = v & 0xFF;
  buf[idx + 1] = (v >> 8) & 0xFF;
}

void enviarFrame(unsigned long id, const byte* datos) {
  const byte tag[4] = {0x44, 0x33, 0x22, 0x11};
  SerialBT.write(tag, 4);
  SerialBT.write((const byte*)&id, 4);
  SerialBT.write(datos, 8);
}

// ==========================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin(PIN_SDA, PIN_SCL);

  if (!ads.begin(0x48)) {
    Serial.println("ERROR: ADS1115 no responde en 0x48");
    while (1) delay(100);
  }

  ads.setGain(GAIN_ONE);                    // +-4,096 V  ->  0,125 mV/bit
  ads.setDataRate(RATE_ADS1115_250SPS);

  // El PC817 invierte: senal alta en el cuadro -> GPIO a masa -> flanco de bajada
  pinMode(PIN_RPM, INPUT);                  // la pull-up es la 10k externa
  ultimoPulso = micros();
  attachInterrupt(digitalPinToInterrupt(PIN_RPM), contarPulso, FALLING);

  SerialBT.begin("RDM-Motorsport");
  Serial.println("ADS1115 OK");
  Serial.print("Entrada de rpm en GPIO"); Serial.print(PIN_RPM);
  Serial.print(" - "); Serial.print(PULSOS_POR_VUELTA);
  Serial.println(" pulsos/vuelta");
  Serial.println("Bluetooth activo como RDM-Motorsport");
}

// ==========================================================
//  Calculo de rpm: se mide el periodo medio, no se cuentan pulsos.
//  Contar en una ventana fija da mala resolucion al ralenti.
// ==========================================================
void actualizarRpm() {
  static unsigned long ultimaEval = 0;
  static bool arrancado = false;
  static bool yaRechazado = false;

  if (millis() - ultimaEval < RPM_VENTANA_MS) return;
  ultimaEval = millis();

  uint32_t p; uint16_t n; uint32_t ult;
  portENTER_CRITICAL(&muxRpm);
  p = periodoAcum; n = pulsosAcum; ult = ultimoPulso;
  periodoAcum = 0; pulsosAcum = 0;
  portEXIT_CRITICAL(&muxRpm);

  if (n >= 2) {
    float periodoMedio = (float)p / n;                       // us por pulso
    rpm = 60000000.0f / (periodoMedio * PULSOS_POR_VUELTA);
    if (rpm > RPM_MAX) rpm = RPM_MAX;
  } else if ((uint32_t)(micros() - ult) > RPM_TIMEOUT_US) {
    // Motor parado: a cero de golpe. Dejar que el filtro decaiga solo
    // tardaba varios segundos en llegar a cero.
    rpm = 0;
    arrancado = false;
    yaRechazado = false;
    rpmFilt = 0;
    return;
  }

  if (!arrancado) {
    if (rpm > 300) { rpmFilt = rpm; arrancado = true; }   // enganche directo
    return;
  }

  // Rechazo de atipicos con una sola oportunidad: si la lectura se dispara
  // respecto a la actual se ignora, pero si la siguiente la confirma se
  // acepta. Un cambio real de regimen solo pierde una ventana.
  float desvio = fabsf(rpm - rpmFilt) / fmaxf(rpmFilt, 300.0f);
  if (desvio > RPM_DESVIO_MAX && !yaRechazado) {
    yaRechazado = true;
    return;
  }
  yaRechazado = false;

  rpmFilt += ALFA_RPM * (rpm - rpmFilt);
  if (rpmFilt < 0) rpmFilt = 0;
}

// ==========================================================
void loop() {
  actualizarRpm();

  // ---------- Lectura de los 4 canales ----------
  float vA0 = ads.computeVolts(ads.readADC_SingleEnded(CH_REF5));
  float vA1 = ads.computeVolts(ads.readADC_SingleEnded(CH_REF3V3));
  float vA2 = ads.computeVolts(ads.readADC_SingleEnded(CH_NTC));
  float vA3 = ads.computeVolts(ads.readADC_SingleEnded(CH_PRESION));

  // ---------- Reconstruccion de los railes ----------
  float v5   = vA0 / DIV_REF;
  float v3v3 = vA1 / DIV_REF;

  // ---------- Presion (ratiometrica sobre el rail de 5V) ----------
  float vSensor = vA3 / DIV_PRESION;
  float psi = 0;
  if (v5 > 1.0) {
    psi = ((vSensor / v5) - 0.1) / 0.8 * PSI_FONDO + OFFSET_PSI;
  }
  float bar = psi / 14.504;

  // ---------- Temperatura (ratiometrica sobre el rail de 3V3) ----------
  float rNTC = -1;
  float temp = -99;
  if (vA2 > 0.005 && v3v3 > 1.0) {
    rNTC = R_FIJA * (v3v3 / vA2 - 1.0);
    temp = rATemperatura(rNTC) + OFFSET_TEMP;
  }

  // ---------- Filtrado ----------
  if (primeraVuelta) {
    presionFilt = bar;
    if (temp > -90) tempFilt = temp;
    primeraVuelta = false;
  } else {
    presionFilt += ALFA_PRESION * (bar - presionFilt);
    if (temp > -90) tempFilt += ALFA_TEMP * (temp - tempFilt);
  }

  // ---------- Margen de presion respecto a lo esperado ----------
  // Negativo = por debajo de lo que deberia dar a ese regimen.
  float pEsperada = fminf(P_MESETA, P_ORDENADA + rpmFilt * P_PENDIENTE);
  float margen = presionFilt - pEsperada;
  bool margenValido = (rpmFilt > 400);   // sin motor girando no significa nada
  if (!margenValido) margen = 0;

  // ---------- Envio a RealDash ----------
  float rNTCsend = constrain(rNTC, -10.0f, 320000.0f);

  if (SerialBT.hasClient()) {
    byte datos[8];

    // 3200 - valores calculados y filtrados
    ponerInt16(datos, 0, (int16_t)(presionFilt * 100));
    ponerInt16(datos, 2, (int16_t)(tempFilt * 10));
    ponerInt16(datos, 4, (int16_t)(v5 * 1000));
    ponerInt16(datos, 6, (int16_t)(contador++));
    enviarFrame(3200, datos);

    // 3201 y 3202 son diagnostico: no hacen falta a 22 Hz. Mandarlas en cada
    // ciclo satura el buffer de SPP ("Write Congested") y tira el Bluetooth.
    static unsigned long ultimoDiag = 0;
    if (millis() - ultimoDiag > 1000) {
      ultimoDiag = millis();

      // 3201 - tensiones crudas de los 4 canales, en mV
      ponerInt16(datos, 0, (int16_t)(vA0 * 1000));
      ponerInt16(datos, 2, (int16_t)(vA1 * 1000));
      ponerInt16(datos, 4, (int16_t)(vA2 * 1000));
      ponerInt16(datos, 6, (int16_t)(vA3 * 1000));
      enviarFrame(3201, datos);

      // 3202 - diagnostico
      ponerInt16(datos, 0, (int16_t)(rNTCsend / 10));
      ponerInt16(datos, 2, (int16_t)(psi * 10));
      ponerInt16(datos, 4, (int16_t)(v3v3 * 1000));
      ponerInt16(datos, 6, (int16_t)(temp * 10));
      enviarFrame(3202, datos);
    }

    // 3203 - rpm y margen de presion
    ponerInt16(datos, 0, (int16_t)rpmFilt);
    ponerInt16(datos, 2, (int16_t)(margen * 100));
    ponerInt16(datos, 4, (int16_t)(pEsperada * 100));
    ponerInt16(datos, 6, (int16_t)(margenValido ? 1 : 0));
    enviarFrame(3203, datos);
  }

  // ---------- Monitor serie (1 vez por segundo) ----------
  static unsigned long ultimoPrint = 0;
  if (millis() - ultimoPrint > 1000) {
    ultimoPrint = millis();

    Serial.print(SerialBT.hasClient() ? "[BT OK]  " : "[sin cliente]  ");
    Serial.print("A0 ref5 "); Serial.print(vA0, 4);
    Serial.print(" | A1 ref3v3 "); Serial.print(vA1, 4);
    Serial.print(" | A2 ntc "); Serial.print(vA2, 4);
    Serial.print(" | A3 presion "); Serial.println(vA3, 4);

    Serial.print("         Rail 5V: "); Serial.print(v5, 3);
    Serial.print(" V   Rail 3V3: "); Serial.print(v3v3, 3); Serial.println(" V");

    Serial.print("         Presion: "); Serial.print(presionFilt, 2);
    Serial.print(" bar ("); Serial.print(psi, 1); Serial.println(" psi)");

    Serial.print("         R_NTC: "); Serial.print(rNTC, 0);
    Serial.print(" ohm   Temp: "); Serial.print(tempFilt, 1);
    Serial.print(" C  (sin filtro "); Serial.print(temp, 1); Serial.println(" C)");

    Serial.print("         RPM: "); Serial.print(rpmFilt, 0);
    Serial.print(" (cruda "); Serial.print(rpm, 0); Serial.print(")");
    Serial.print("   Esperada: "); Serial.print(pEsperada, 2);
    Serial.print(" bar   Margen: ");
    if (margenValido) { Serial.print(margen, 2); Serial.println(" bar"); }
    else              { Serial.println("(motor parado)"); }

    Serial.println("-----------------------------------------------");
  }

  delay(30);   // ~20-25 Hz
}