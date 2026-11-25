#pragma once
// ==========================================================
//  Donde se guardan los registros: solo en la microSD.
//  Sin tarjeta no se graba nada (el resto funciona igual). La flash interna
//  ya no se usa: ese espacio es para el firmware (WiFi, etc.).
//
//  Comandos por el puerto serie (115200, con el monitor o con tools/descargar.py):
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

enum class Medio : uint8_t { NINGUNO = 0, SD_CARD = 1 };

Medio iniciarAlmacen(SPIClass& spi, int pinCs, uint32_t frecuencia);
Medio medioActivo();
fs::FS* fsActivo();

// Devuelve true si se ha recibido algun comando (a partir de ahi no se graba).
// detener() se llama una vez, antes de atender el primer comando.
bool atenderComandosSerie(void (*detener)());
