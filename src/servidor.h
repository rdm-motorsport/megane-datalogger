#pragma once
// ==========================================================
//  Descarga de los registros de la microSD por WiFi
//
//  Con el ordenador en la misma WiFi (el punto de acceso del movil):
//    http://<ip del ESP32>/        lista con enlaces (vale tambien desde el movil)
//    http://<ip>/lista             JSON [{"n": nombre, "t": bytes, "uso": true/false}]
//    http://<ip>/f?n=<nombre>      el fichero
//  "uso" = lo esta grabando ahora (se puede bajar, pero sigue creciendo).
//  Tambien responde como rdm-datalogger.local (mDNS). Lo usa tools/descargar_wifi.py.
//  Va en una tarea aparte (nucleo 0): no frena el loop.
// ==========================================================
#include <Arduino.h>
#include <FS.h>

// enUso(nombre): true si el fichero se esta grabando ahora mismo.
void iniciarServidorArchivos(fs::FS& fs, bool (*enUso)(const char* nombre));
