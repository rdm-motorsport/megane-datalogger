#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <BluetoothSerial.h>
#include "esp_rom_sys.h"     // esp_rom_delay_us (seguro dentro de la ISR)
#include "soc/gpio_reg.h"    // GPIO_IN_REG: lectura directa del pin en la ISR
#include <SPI.h>
#include <SD.h>
#include "registro.h"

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

// Tarjeta microSD por SPI. No se usan los pines SPI por defecto porque el
// MOSI por defecto es el GPIO23, que es el de rpm.
// El modulo azul (regulador AMS1117 + 74LVC125) se alimenta a 5 V, no a 3V3.
const int PIN_SD_SCK  = 18;
const int PIN_SD_MISO = 19;
const int PIN_SD_MOSI = 21;
const int PIN_SD_CS   = 22;
const uint32_t SD_FRECUENCIA = 10000000;   // 10 MHz: margen con cables largos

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

// Por que se descartaron la media por ventanas y el rechazo de atipicos:
//  - Un pulso falso entre dos buenos parte un periodo en dos y la media de
//    la ventana sube ~14 % al ralenti (~+120 rpm). Esos eran los saltos.
//  - El rechazo de atipicos (>40 %) no veia esos saltos, y al cortar gas
//    tiraba una de cada dos ventanas: de ahi la "inercia".
// Ahora: cada periodo entre pulsos se guarda y las rpm salen de la MEDIANA
// de los ultimos N. Un pulso falso aislado produce dos periodos cortos que
// la mediana ignora, sin anadir retardo a los cambios reales.
const int RPM_N_MEDIANA = 5;

// Tiempo que se espera tras el flanco antes de comprobar que la linea esta
// realmente baja. El ESP32 no tiene histeresis y con flancos lentos (PC817 +
// pull-up de 10k) la interrupcion FALLING puede saltar tambien en la SUBIDA.
// Si tras este tiempo la linea esta alta, no era un flanco de bajada real.
const uint32_t RPM_CONFIRMAR_US = 10;

// Buffer circular de marcas de tiempo: la interrupcion solo apunta cuando
// llego cada pulso y todo el calculo se hace en el loop.
const uint32_t RPM_BUF_N = 256;             // potencia de 2. Holgado: una
                                            // escritura lenta en la SD puede
                                            // parar el loop ~200 ms
volatile uint32_t bufPulsos[RPM_BUF_N];
volatile uint32_t bufCabeza = 0;            // total de pulsos escritos (ISR)
uint32_t bufCola = 0;                       // total de pulsos leidos (loop)
volatile uint32_t ultimoFlanco = 0;
volatile uint32_t flancosDescartados = 0;   // diagnostico (trama 3204)

void IRAM_ATTR contarPulso() {
  uint32_t ahora = micros();
  esp_rom_delay_us(RPM_CONFIRMAR_US);
  if (REG_READ(GPIO_IN_REG) & (1UL << PIN_RPM)) {   // linea alta: falso
    flancosDescartados++;
    return;
  }
  if (ahora - ultimoFlanco < RPM_ANTIRREBOTE_US) {
    flancosDescartados++;
    return;
  }
  ultimoFlanco = ahora;
  bufPulsos[bufCabeza % RPM_BUF_N] = ahora;
  bufCabeza++;
}

float rpm = 0;                // sin filtro (mediana)
uint32_t periodoMediana = 0;  // us, diagnostico

// ---------- Registro en microSD ----------
// log_NNNN.csv: una linea por vuelta del loop (~20 Hz) con todas las medidas.
// pul_NNNN.csv: marca de tiempo (us) de cada pulso de rpm aceptado. Sirve para
//               depurar el calculo de rpm fuera del coche. Se puede apagar.
const bool LOG_PULSOS = true;
SPIClass spiSD(HSPI);
Registro regDatos;
Registro regPulsos;
const unsigned long VOLCADO_MS = 1000;

// ---------- Presion esperada segun regimen (K4M) ----------
// Rampa hasta ~4000 rpm y meseta en la valvula de descarga.
const float P_MESETA   = 3.9;      // bar, tope de la valvula
const float P_ORDENADA = 0.25;     // bar a 0 rpm (extrapolado)
const float P_PENDIENTE = 0.0009;  // bar por rpm

// ---------- Filtrado exponencial ----------
const float ALFA_PRESION = 0.25;   // rapido: la presion importa al instante
const float ALFA_TEMP    = 0.03;   // lento: la temperatura no salta
// rpm: se evalua en cada vuelta del loop (~50 ms). Con 0,5 la constante es
// ~70 ms: suaviza el ultimo escalon sin dar inercia. La mediana ya quita el
// ruido; si se quiere aguja mas tranquila, mejor amortiguar en RealDash.
const float ALFA_RPM     = 0.5;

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
  ultimoFlanco = micros();
  attachInterrupt(digitalPinToInterrupt(PIN_RPM), contarPulso, FALLING);

  // ---------- microSD ----------
  // Si no hay tarjeta, el resto funciona igual.
  spiSD.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (SD.begin(PIN_SD_CS, spiSD, SD_FRECUENCIA)) {
    int sesion = siguienteSesion(SD);
    char ruta[24];
    snprintf(ruta, sizeof(ruta), "/log_%04d.csv", sesion);
    regDatos.abrir(SD, ruta,
        "ms,presion_bar,temp_c,rpm,rpm_cruda,periodo_us,descartados,"
        "p_esperada_bar,margen_bar,rail5_v,rail3v3_v,a0_v,a1_v,a2_v,a3_v,"
        "psi_crudo,r_ntc_ohm,temp_cruda_c,bt");
    if (LOG_PULSOS) {
      snprintf(ruta, sizeof(ruta), "/pul_%04d.csv", sesion);
      regPulsos.abrir(SD, ruta, "t_us");
    }
    if (regDatos.activo()) {
      Serial.print("SD OK - grabando en "); Serial.println(regDatos.ruta());
    } else {
      Serial.println("SD: no se pudo crear el fichero");
    }
  } else {
    Serial.println("SD: no detectada, se sigue sin registro");
  }

  SerialBT.begin("RDM-Motorsport");
  Serial.println("ADS1115 OK");
  Serial.print("Entrada de rpm en GPIO"); Serial.print(PIN_RPM);
  Serial.print(" - "); Serial.print(PULSOS_POR_VUELTA);
  Serial.println(" pulsos/vuelta");
  Serial.println("Bluetooth activo como RDM-Motorsport");
}

// ==========================================================
//  Calculo de rpm: mediana de los ultimos periodos entre pulsos.
//  Se llama en cada vuelta del loop.
// ==========================================================
void actualizarRpm() {
  static uint32_t periodos[RPM_N_MEDIANA];
  static int nPeriodos = 0;
  static int idxPeriodo = 0;
  static uint32_t tUltimo = 0;
  static bool hayUltimo = false;

  // 1) Pasar los pulsos nuevos del buffer a la lista de periodos
  uint32_t cabeza = bufCabeza;
  if (cabeza - bufCola > RPM_BUF_N) {      // desbordado (no deberia pasar):
    bufCola = cabeza - RPM_BUF_N;          // quedarse con los mas recientes
    hayUltimo = false;
    nPeriodos = 0;
    idxPeriodo = 0;
  }
  while (bufCola != cabeza) {
    uint32_t t = bufPulsos[bufCola % RPM_BUF_N];
    bufCola++;
    regPulsos.printf("%lu\n", (unsigned long)t);
    if (hayUltimo) {
      uint32_t p = t - tUltimo;
      if (p < RPM_TIMEOUT_US) {
        periodos[idxPeriodo] = p;
        idxPeriodo = (idxPeriodo + 1) % RPM_N_MEDIANA;
        if (nPeriodos < RPM_N_MEDIANA) nPeriodos++;
      } else {
        nPeriodos = 0;                     // venia de parado: empezar de cero
        idxPeriodo = 0;
      }
    }
    tUltimo = t;
    hayUltimo = true;
  }

  // 2) Motor parado: a cero de golpe
  uint32_t desdeUltimo = micros() - tUltimo;
  if (!hayUltimo || desdeUltimo > RPM_TIMEOUT_US) {
    rpm = 0;
    rpmFilt = 0;
    periodoMediana = 0;
    nPeriodos = 0;
    idxPeriodo = 0;
    return;
  }
  if (nPeriodos < 3) return;               // arrancando: aun pocos datos

  // 3) Mediana de los periodos guardados
  uint32_t orden[RPM_N_MEDIANA];
  for (int i = 0; i < nPeriodos; i++) orden[i] = periodos[i];
  for (int i = 1; i < nPeriodos; i++) {    // insercion: son 5 elementos
    uint32_t v = orden[i];
    int j = i - 1;
    while (j >= 0 && orden[j] > v) { orden[j + 1] = orden[j]; j--; }
    orden[j + 1] = v;
  }
  periodoMediana = orden[nPeriodos / 2];

  // Si el siguiente pulso ya llega claramente tarde, el motor va mas lento
  // de lo que dice la mediana: no esperar a que llegue para bajar.
  float periodo = (float)periodoMediana;
  float retraso = desdeUltimo * 0.8f;
  if (retraso > periodo) periodo = retraso;

  rpm = 60000000.0f / (periodo * PULSOS_POR_VUELTA);
  if (rpm > RPM_MAX) rpm = RPM_MAX;

  // 4) Filtro ligero (enganche directo al arrancar)
  if (rpmFilt == 0) rpmFilt = rpm;
  else              rpmFilt += ALFA_RPM * (rpm - rpmFilt);
}

// 0 = sin tarjeta, 1 = grabando, 2 = dejo de grabar por un error
int16_t estadoSD() {
  if (regDatos.activo()) return 1;
  if (regDatos.fallo())  return 2;
  return 0;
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

  // ---------- Registro en microSD ----------
  regDatos.printf("%lu,%.3f,%.2f,%.0f,%.0f,%lu,%lu,%.3f,%.3f,%.4f,%.4f,"
                  "%.5f,%.5f,%.5f,%.5f,%.2f,%.0f,%.2f,%d\n",
                  millis(), presionFilt, tempFilt, rpmFilt, rpm,
                  (unsigned long)periodoMediana, (unsigned long)flancosDescartados,
                  pEsperada, margen, v5, v3v3, vA0, vA1, vA2, vA3,
                  psi, rNTC, temp, SerialBT.hasClient() ? 1 : 0);

  static unsigned long ultimoVolcado = 0;
  if (millis() - ultimoVolcado > VOLCADO_MS) {
    ultimoVolcado = millis();
    regDatos.volcar();
    regPulsos.volcar();
  }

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

      // 3204 - diagnostico de rpm
      uint32_t desc = flancosDescartados;
      ponerInt16(datos, 0, (int16_t)(desc & 0x7FFF));            // flancos descartados (acumulado)
      ponerInt16(datos, 2, (int16_t)rpm);                        // rpm sin filtro (mediana)
      ponerInt16(datos, 4, (int16_t)min(periodoMediana / 10, (uint32_t)32767)); // periodo, x10 us
      ponerInt16(datos, 6, estadoSD());                          // 0 sin SD, 1 grabando, 2 error
      enviarFrame(3204, datos);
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
    Serial.print(" (cruda "); Serial.print(rpm, 0);
    Serial.print(", periodo "); Serial.print(periodoMediana);
    Serial.print(" us, descartados "); Serial.print(flancosDescartados);
    Serial.print(")");
    Serial.print("   Esperada: "); Serial.print(pEsperada, 2);
    Serial.print(" bar   Margen: ");
    if (margenValido) { Serial.print(margen, 2); Serial.println(" bar"); }
    else              { Serial.println("(motor parado)"); }

    Serial.print("         SD: ");
    switch (estadoSD()) {
      case 1:  Serial.println(regDatos.ruta()); break;
      case 2:  Serial.println("ERROR de escritura, registro parado"); break;
      default: Serial.println("sin tarjeta"); break;
    }

    Serial.println("-----------------------------------------------");
  }

  delay(30);   // ~20-25 Hz
}