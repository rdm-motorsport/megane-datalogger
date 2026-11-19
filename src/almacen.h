#pragma once
// ==========================================================
//  Donde se guardan los registros
//  - microSD si esta montada (sin limite practico).
//  - Si no, la flash interna del ESP32 (LittleFS, ~2 MB, unos 30 min con
//    GPS). Se descarga por USB con tools/descargar.py.
//
//  Comandos por el puerto serie (115200, con el monitor o con el script):
//    ls             lista los ficheros y el espacio libre
//    get <fichero>  envia el fichero (para el script de descarga)
//    rm <fichero>   borra un fichero
//    rmall          borra todos los registros
//    rapido         pasa el puerto serie a 921600 hasta el siguiente reinicio
//  Al recibir cualquier comando se deja de grabar hasta reiniciar, para no
//  tocar los ficheros mientras se descargan.
// ==========================================================
#include <Arduino.h>
#include <FS.h>
#include <SPI.h>

enum class Medio : uint8_t { NINGUNO = 0, SD_CARD = 1, FLASH = 3 };

// Intenta la SD y, si no hay, la flash interna.
Medio iniciarAlmacen(SPIClass& spi, int pinCs, uint32_t frecuencia);
Medio medioActivo();
fs::FS* fsActivo();

// Devuelve true si se ha recibido algun comando (a partir de ahi no se graba).
// detener() se llama una vez, antes de atender el primer comando.
bool atenderComandosSerie(void (*detener)());
