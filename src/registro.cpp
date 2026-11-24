#include "registro.h"
#include <stdarg.h>

bool Registro::abrir(fs::FS& fs, const char* ruta, const char* cabecera) {
  strlcpy(ruta_, ruta, sizeof(ruta_));
  f = fs.open(ruta, FILE_WRITE);
  if (!f) return false;
  ok = true;
  error = false;
  n = 0;
  printf("%s\n", cabecera);
  volcar();
  return ok;
}

void Registro::printf(const char* fmt, ...) {
  if (!ok) return;
  for (int intento = 0; intento < 2; intento++) {
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf + n, TAM_BUF - n, fmt, args);
    va_end(args);
    if (len < 0) return;
    if ((size_t)len < TAM_BUF - n) { n += len; return; }   // cabe
    // No cabe: lo que se haya escrito a medias se descarta (n no avanza),
    // se vacia el buffer y se reintenta una vez.
    escribirBuffer();
    if (!ok) return;
  }
}

void Registro::escribirBuffer() {
  if (!ok || n == 0) return;
  size_t escritos = f.write((const uint8_t*)buf, n);
  if (escritos != n) {          // tarjeta llena o extraida
    ok = false;
    error = true;
    f.close();
  }
  n = 0;
}

void Registro::volcar() {
  escribirBuffer();
  if (ok) f.flush();
}

void Registro::cerrar() {
  if (!ok) return;
  volcar();
  if (ok) f.close();
  ok = false;
}

bool Registro::renombrar(fs::FS& fs, const char* nueva) {
  if (!ok) return false;
  volcar();
  if (!ok) return false;
  f.close();
  bool hecho = fs.rename(ruta_, nueva);
  if (hecho) strlcpy(ruta_, nueva, sizeof(ruta_));
  f = fs.open(ruta_, FILE_APPEND);
  if (!f) { ok = false; error = true; }
  return hecho;
}

int siguienteSesion(fs::FS& fs) {
  int maximo = 0;
  fs::File raiz = fs.open("/");
  if (!raiz) return 1;
  fs::File e;
  while ((e = raiz.openNextFile())) {
    const char* nombre = e.name();           // segun la version, con o sin '/'
    const char* p = strstr(nombre, "log_");
    if (p) {
      int num = atoi(p + 4);
      if (num > maximo) maximo = num;
    }
    e.close();
  }
  raiz.close();
  return maximo + 1;
}
