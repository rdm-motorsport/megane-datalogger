#include "almacen.h"
#include <SD.h>
#include <LittleFS.h>

static Medio medio = Medio::NINGUNO;

Medio iniciarAlmacen(SPIClass& spi, int pinCs, uint32_t frecuencia) {
  if (SD.begin(pinCs, spi, frecuencia)) {
    medio = Medio::SD_CARD;
  } else if (LittleFS.begin(true)) {         // true: la formatea la primera vez
    medio = Medio::FLASH;
  } else {
    medio = Medio::NINGUNO;
  }
  return medio;
}

Medio medioActivo() { return medio; }

fs::FS* fsActivo() {
  switch (medio) {
    case Medio::SD_CARD: return &SD;
    case Medio::FLASH:   return &LittleFS;
    default:             return nullptr;
  }
}

// ---------------------------------------------------------------- comandos
static void espacio(uint64_t& total, uint64_t& usado) {
  if (medio == Medio::SD_CARD) { total = SD.totalBytes(); usado = SD.usedBytes(); }
  else if (medio == Medio::FLASH) { total = LittleFS.totalBytes(); usado = LittleFS.usedBytes(); }
  else { total = usado = 0; }
}

static String nombreBase(const char* n) {
  String s(n);
  int i = s.lastIndexOf('/');
  return i >= 0 ? s.substring(i + 1) : s;
}

static void listar() {
  fs::FS* fs = fsActivo();
  if (!fs) { Serial.println("#ERROR sin almacenamiento"); return; }
  File raiz = fs->open("/");
  File f;
  while ((f = raiz.openNextFile())) {
    if (!f.isDirectory()) {
      Serial.printf("FICHERO %s %u\n", nombreBase(f.name()).c_str(), (unsigned)f.size());
    }
    f.close();
  }
  raiz.close();
  uint64_t total, usado;
  espacio(total, usado);
  Serial.printf("#FINLS %s libre=%llu total=%llu\n",
                medio == Medio::SD_CARD ? "SD" : "FLASH", total - usado, total);
}

static void enviar(const String& nombre) {
  fs::FS* fs = fsActivo();
  String ruta = "/" + nombre;
  if (!fs || !fs->exists(ruta)) { Serial.printf("#ERROR no existe %s\n", nombre.c_str()); return; }
  File f = fs->open(ruta, FILE_READ);
  Serial.printf("#INICIO %s %u\n", nombre.c_str(), (unsigned)f.size());
  uint8_t buf[512];
  size_t n;
  while ((n = f.read(buf, sizeof(buf))) > 0) Serial.write(buf, n);
  f.close();
  Serial.print("\n#FIN\n");
}

static void borrar(const String& nombre) {
  fs::FS* fs = fsActivo();
  if (fs && fs->remove("/" + nombre)) Serial.printf("#OK borrado %s\n", nombre.c_str());
  else Serial.printf("#ERROR no se pudo borrar %s\n", nombre.c_str());
}

static void borrarTodo() {
  fs::FS* fs = fsActivo();
  if (!fs) return;
  // Se recogen primero los nombres: borrar mientras se recorre no es fiable.
  String nombres[64];
  int n = 0;
  File raiz = fs->open("/");
  File f;
  while ((f = raiz.openNextFile()) && n < 64) {
    if (!f.isDirectory()) nombres[n++] = nombreBase(f.name());
    f.close();
  }
  raiz.close();
  for (int i = 0; i < n; i++) fs->remove("/" + nombres[i]);
  Serial.printf("#OK borrados %d ficheros\n", n);
}

bool atenderComandosSerie(void (*detener)()) {
  static bool enModoComandos = false;
  static String linea;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (linea.length() < 80) linea += c; continue; }
    String cmd = linea;
    linea = "";
    cmd.trim();
    if (cmd.length() == 0) continue;

    if (!enModoComandos) {
      enModoComandos = true;
      detener();                              // cerrar ficheros antes de tocarlos
      Serial.println("#OK grabacion detenida hasta reiniciar");
    }
    if (cmd == "ls")                 listar();
    else if (cmd.startsWith("get ")) enviar(cmd.substring(4));
    else if (cmd.startsWith("rm "))  borrar(cmd.substring(3));
    else if (cmd == "rmall")         borrarTodo();
    else if (cmd == "rapido") {
      Serial.println("#OK 921600");
      Serial.flush();
      Serial.updateBaudRate(921600);
    }
    else Serial.printf("#ERROR comando desconocido: %s\n", cmd.c_str());
  }
  return enModoComandos;
}
