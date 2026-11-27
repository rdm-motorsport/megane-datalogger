#include "enlace.h"
#include <lwip/sockets.h>
#include <errno.h>

void EnlaceRealDash::atender() {
  bool hayWifi = WiFi.status() == WL_CONNECTED;
  if (hayWifi && !servidor_) {
    servidor_ = new WiFiServer(puerto_);
    servidor_->begin();
    servidor_->setNoDelay(true);
  }
  if (hayWifi && (uint32_t)WiFi.localIP() != ipAnunciada_) {
    ipAnunciada_ = (uint32_t)WiFi.localIP();
    Serial.printf("RealDash por WiFi: IP %s puerto %u (punto de acceso %s)\n",
                  WiFi.localIP().toString().c_str(), puerto_, WiFi.gatewayIP().toString().c_str());
  }
  if (!servidor_) { conectado_ = false; return; }
  if (servidor_->hasClient()) {
    WiFiClient nuevo = servidor_->available();
    if (cliente_) cliente_.stop();            // solo un RealDash a la vez: gana el ultimo
    cliente_ = nuevo;
    cliente_.setNoDelay(true);
    Serial.printf("RealDash conectado desde %s\n", cliente_.remoteIP().toString().c_str());
  }
  conectado_ = cliente_ && cliente_.connected();
  if (conectado_) {
    uint8_t tirar[64];
    for (int i = 0; i < 4 && cliente_.available(); i++) cliente_.read(tirar, sizeof(tirar));
  }
}

size_t EnlaceRealDash::write(const uint8_t* b, size_t n) {
  if (!conectado_) return 0;
  int r = send(cliente_.fd(), b, n, MSG_DONTWAIT);
  if (r < 0) {
    if (errno != EAGAIN && errno != EWOULDBLOCK) { cliente_.stop(); conectado_ = false; }
    return 0;
  }
  return (size_t)r;
}

void EnlaceRealDash::imprimir() {
  if (WiFi.status() != WL_CONNECTED) { Serial.println("         RealDash WiFi: sin WiFi"); return; }
  Serial.printf("         RealDash WiFi: IP %s puerto %u, %s\n", WiFi.localIP().toString().c_str(), puerto_,
                conectado_ ? "conectado" : "esperando a RealDash");
}
