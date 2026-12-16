#include <dummy.h>

#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClient.h>
#include <ArduinoJson.h>
#include <SoftwareSerial.h> // Necessário para comunicação bidirecional

const char* ssid = "iPhone de Gabriel";
const char* password = "pepadengosa";

// API local no Laragon (PC na mesma rede do hotspot). Se o IP do PC mudar, ajuste aqui.
const char* getUrl = "http://172.20.10.4/DosagemApi/demanda/conDemandaHardware.php";
const char* statusUrl = "http://172.20.10.4/DosagemApi/demanda/atuStatusDemanda.php";

// Mesmo valor de HARDWARE_TOKEN em DosagemApi/config/hardware.php
const char* DEVICE_TOKEN = "f92ccb21b845b0286a95d3318a96051a80953f4c65c75393";

// Configura a serial para o Arduino
SoftwareSerial serialArduino(14, 12); // 14 é o RX (recebe do Uno), 12 é o TX (envia para o Uno)

// ============================================================================
// FLUXO
//   1. Usuário cria a demanda na web (status 0). O ESP acha a demanda e envia
//      REF:<litros> ao Arduino, que fica "armado".
//   2. No equipamento, SUBIR: o Arduino sobe, tomba e pesa; envia PIN:<peso> e
//      fica com a válvula fechada aguardando.
//   3. Usuário clica "Iniciar" na web (status 3). O ESP grava status 1 com o peso
//      inicial e SÓ ENTÃO envia LIB; o Arduino abre a válvula e dosa.
//      Ou: botão SUBIR no equipamento -> Arduino envia STS:DOSANDO e o ESP grava
//      o status 1 (0 -> 1) e acompanha o ciclo até o fim do mesmo jeito.
//   4. Arduino pesa de novo (PFI) e desce; ao chegar em STANDBY o ESP grava status 2.
//   5. Interrupção depois do LIB vira status 4, e a API devolve ao barril o volume
//      que não foi dosado. Antes do LIB, nada muda no banco.
// ============================================================================

enum Fase {
  FASE_OCIOSO,              // Procurando uma demanda pendente para armar o Arduino
  FASE_ARMANDO,             // REF enviado; aguardando ACK do Arduino
  FASE_ARMADO,              // Arduino armado; aguardando SUBIR/pesagem no equipamento
  FASE_AGUARDANDO_INICIAR,  // Barril pesado; aguardando o "Iniciar" na web
  FASE_LIBERANDO,           // Demanda em status 1; LIB enviado, aguardando ACK
  FASE_EM_DOSAGEM,          // Arduino dosando / finalizando o ciclo
  FASE_FINALIZANDO,         // Gravando status 2 na API
  FASE_CANCELANDO           // Gravando status 4 na API
};

enum ResultadoApi {
  API_OK,         // Atualização aceita
  API_DEFINITIVO, // Recusa que não muda com nova tentativa (409, 400, 404)
  API_FALHA       // Falha transitória (rede, 5xx, 429): tentar de novo
};

// Resultado da consulta de uma demanda específica
enum SituacaoDemanda { DEMANDA_ERRO, DEMANDA_SUMIU, DEMANDA_PENDENTE, DEMANDA_INICIADA };

const unsigned long INTERVALO_CONSULTA_MS = 11000;   // API aceita 1 consulta a cada 10 s
const unsigned long INTERVALO_REENVIO_MS = 3000;
const unsigned long TIMEOUT_ACK_MS = 30000;
const unsigned long INTERVALO_RETRY_FINAL_MS = 10000;
const unsigned long INTERVALO_RETRY_CANCEL_MS = 5000;

Fase fase = FASE_OCIOSO;
int idDemanda = 0;
float volumeDesejado = 0.0;
float pesoInicial = 0.0;
float pesoFinal = 0.0;
bool pesoFinalRecebido = false;
float volumeDosado = 0.0;
// Dosagem iniciada pelo botão SUBIR no equipamento (sem "Iniciar" na web):
// o status 1 ainda precisa ser gravado na API.
bool inicioLocalPendente = false;
const unsigned long INTERVALO_RETRY_INICIO_MS = 5000;

unsigned long ultimaConsulta = 0;
bool consultouAlgumaVez = false;
unsigned long inicioEsperaAck = 0;
unsigned long ultimoEnvio = 0;
unsigned long ultimaTentativaApi = 0;
bool primeiraTentativaApi = true;

String bufferUART;

const char* nomeFase(Fase f) {
  switch (f) {
    case FASE_OCIOSO: return "OCIOSO";
    case FASE_ARMANDO: return "ARMANDO";
    case FASE_ARMADO: return "ARMADO";
    case FASE_AGUARDANDO_INICIAR: return "AGUARDANDO_INICIAR";
    case FASE_LIBERANDO: return "LIBERANDO";
    case FASE_EM_DOSAGEM: return "EM_DOSAGEM";
    case FASE_FINALIZANDO: return "FINALIZANDO";
    case FASE_CANCELANDO: return "CANCELANDO";
  }
  return "?";
}

void mudarFase(Fase nova) {
  if (nova != fase) {
    Serial.printf("FASE: %s -> %s\n", nomeFase(fase), nomeFase(nova));
    fase = nova;
  }
}

void resetarCiclo() {
  idDemanda = 0;
  volumeDesejado = 0.0;
  pesoInicial = 0.0;
  pesoFinal = 0.0;
  pesoFinalRecebido = false;
  volumeDosado = 0.0;
  inicioLocalPendente = false;
  mudarFase(FASE_OCIOSO);
}

void iniciarTentativasApi(Fase nova) {
  primeiraTentativaApi = true;
  mudarFase(nova);
}

void iniciarCancelamento(const char* motivo) {
  Serial.printf("Demanda #%d sera cancelada: %s\n", idDemanda, motivo);
  iniciarTentativasApi(FASE_CANCELANDO);
}

bool podeConsultar() {
  return !consultouAlgumaVez || millis() - ultimaConsulta >= INTERVALO_CONSULTA_MS;
}

void marcarConsulta() {
  consultouAlgumaVez = true;
  ultimaConsulta = millis();
}

void enviarArduino(const String& comando) {
  ultimoEnvio = millis();
  serialArduino.println(comando);
  Serial.print("UART TX -> ");
  Serial.println(comando);
}

String comandoReferencia() {
  return "REF:" + String(volumeDesejado, 2);
}

// ---------------------------------------------------------------------------
// API
// ---------------------------------------------------------------------------

// GET no conDemandaHardware; idFiltro = 0 busca a demanda pendente mais recente.
// Retorna o código HTTP e preenche o documento com a resposta.
int consultarDemandas(int idFiltro, JsonDocument& doc) {
  WiFiClient client;
  HTTPClient http;
  http.setTimeout(8000);

  String url = getUrl;
  if (idFiltro > 0) {
    url += "?idDemanda=" + String(idFiltro);
  }

  if (!http.begin(client, url)) {
    Serial.println("API: nao foi possivel iniciar a consulta de demandas.");
    return -1;
  }
  http.addHeader("X-Device-Token", DEVICE_TOKEN);

  int httpCode = http.GET();
  String payload;
  if (httpCode == HTTP_CODE_OK) {
    payload = http.getString();
  }
  http.end();

  if (httpCode != HTTP_CODE_OK) {
    Serial.printf("API: consulta de demandas falhou (HTTP %d).\n", httpCode);
    if (httpCode == 401) {
      Serial.println("API: token do equipamento recusado; confira DEVICE_TOKEN.");
    }
    return httpCode;
  }

  DeserializationError erroJson = deserializeJson(doc, payload);
  if (erroJson || !doc.is<JsonArray>()) {
    Serial.printf("API: resposta de demandas invalida: %s\n", erroJson.c_str());
    return -2;
  }
  return httpCode;
}

// Busca a demanda pendente (status 0 ou 3) mais recente. Retorna true se encontrou.
bool buscarDemandaPendente(int& id, float& volume) {
  JsonDocument doc;
  if (consultarDemandas(0, doc) != HTTP_CODE_OK || doc.size() == 0) {
    return false;
  }
  id = doc[0]["idDemanda"] | 0;
  volume = doc[0]["vlLitrosDemanda"] | 0.0f;
  return id > 0 && volume > 0.0;
}

// Consulta a situação da demanda armada.
SituacaoDemanda consultarSituacao(int id) {
  JsonDocument doc;
  if (consultarDemandas(id, doc) != HTTP_CODE_OK) {
    return DEMANDA_ERRO;
  }
  if (doc.size() == 0) {
    return DEMANDA_SUMIU; // excluída na web
  }
  int status = doc[0]["status"] | -1;
  float volume = doc[0]["vlLitrosDemanda"] | 0.0f;
  if (status == 3) return DEMANDA_INICIADA;
  if (status == 0 && fabs(volume - volumeDesejado) <= 0.01) return DEMANDA_PENDENTE;
  return DEMANDA_SUMIU; // mudou de estado ou de volume fora do equipamento
}

// Envia uma mudança de status da demanda para a API.
ResultadoApi atualizarStatus(int id, int novoStatus, float peso, float volume) {
  WiFiClient client;
  HTTPClient http;
  http.setTimeout(8000);

  if (!http.begin(client, statusUrl)) {
    Serial.printf("API: nao foi possivel iniciar a requisicao para demanda #%d.\n", id);
    return API_FALHA;
  }

  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Device-Token", DEVICE_TOKEN);

  JsonDocument corpo;
  corpo["idDemanda"] = id;
  corpo["status"] = novoStatus;
  corpo["peso"] = peso;
  corpo["volumeDosado"] = volume;
  String jsonPost;
  serializeJson(corpo, jsonPost);

  int httpCode = http.POST(jsonPost);
  String payload = http.getString();
  http.end();

  JsonDocument resposta;
  DeserializationError erroJson = deserializeJson(resposta, payload);
  if (httpCode >= 200 && httpCode < 300 && !erroJson && resposta["success"] == true) {
    Serial.printf("API: demanda #%d -> status %d registrado.\n", id, novoStatus);
    return API_OK;
  }

  Serial.printf("API: falha ao atualizar demanda #%d para status %d (HTTP %d).\n",
                id, novoStatus, httpCode);
  if (httpCode < 0) {
    Serial.print("API transporte: ");
    Serial.println(HTTPClient::errorToString(httpCode));
    Serial.printf("Wi-Fi status=%d | RSSI=%d dBm\n", WiFi.status(), WiFi.RSSI());
  }
  if (payload.length() > 0) {
    Serial.print("API resposta: ");
    Serial.println(payload);
  }
  if (httpCode == 401) {
    Serial.println("API: token do equipamento recusado; confira DEVICE_TOKEN.");
  }

  if (httpCode == 409 || httpCode == 400 || httpCode == 404) {
    return API_DEFINITIVO;
  }
  return API_FALHA;
}

// ---------------------------------------------------------------------------
// Mensagens do Arduino
// ---------------------------------------------------------------------------
void processarLinhaArduino(const String& linha) {
  if (linha.startsWith("ACK:")) {
    Serial.print("UART RX <- ");
    Serial.println(linha);
    if (fase == FASE_ARMANDO && linha.startsWith("ACK:REF")) {
      Serial.printf("Arduino armado com a demanda #%d (%.2f L). Aperte SUBIR no equipamento.\n",
                    idDemanda, volumeDesejado);
      mudarFase(FASE_ARMADO);
    } else if (fase == FASE_LIBERANDO && linha == "ACK:LIB") {
      Serial.println("Arduino confirmou a liberacao; dosagem em andamento.");
      mudarFase(FASE_EM_DOSAGEM);
    }
    return;
  }

  if (linha.startsWith("PIN:")) {
    float peso = linha.substring(4).toFloat();
    if (peso < 0.0) {
      Serial.printf("UART RX <- %s | peso inicial negativo; ignorado.\n", linha.c_str());
      return;
    }
    if (fase == FASE_ARMADO) {
      pesoInicial = peso;
      Serial.printf("UART RX <- %s | barril pesado; aguardando \"Iniciar\" na web.\n", linha.c_str());
      if (peso == 0.0) {
        Serial.println("AVISO: balanca leu 0,00 kg; confira a celula de carga/tara. O ciclo segue.");
      }
      mudarFase(FASE_AGUARDANDO_INICIAR);
    } else if (fase == FASE_AGUARDANDO_INICIAR) {
      pesoInicial = peso; // reaviso periódico do Arduino
    }
    return;
  }

  if (linha.startsWith("VOL:")) {
    volumeDosado = linha.substring(4).toFloat();
    Serial.printf("UART RX <- %s | volume dosado.\n", linha.c_str());
    return;
  }

  if (linha.startsWith("PFI:")) {
    float peso = linha.substring(4).toFloat();
    if (fase == FASE_EM_DOSAGEM && peso >= 0.0) {
      pesoFinal = peso;
      pesoFinalRecebido = true;
    }
    Serial.printf("UART RX <- %s | peso final %s.\n", linha.c_str(),
                  peso >= 0.0 ? "recebido" : "invalido");
    return;
  }

  if (linha.startsWith("STS:")) {
    String st = linha.substring(4);
    if (st != "AGUARDANDO") { // o reaviso periódico não precisa poluir o log
      Serial.print("Status do Arduino: ");
      Serial.println(st);
    }

    switch (fase) {
      case FASE_ARMADO:
      case FASE_AGUARDANDO_INICIAR:
        // Antes do LIB nada foi dosado e o banco não mudou: volta a procurar
        // a demanda e rearma o Arduino.
        if (st == "DESARMADO" || st == "CANCELADO") {
          Serial.println("Arduino desarmado antes da liberacao; a demanda sera rearmada.");
          resetarCiclo();
        } else if (st == "DOSANDO" && fase == FASE_AGUARDANDO_INICIAR) {
          // Dosagem liberada pelo botão SUBIR no equipamento: assume a demanda
          // e acompanha o ciclo até o fim, como se viesse do "Iniciar" da web.
          Serial.printf("Dosagem iniciada no equipamento; registrando demanda #%d como em andamento.\n",
                        idDemanda);
          volumeDosado = 0.0;
          pesoFinalRecebido = false;
          inicioLocalPendente = true;
          primeiraTentativaApi = true;
          mudarFase(FASE_EM_DOSAGEM);
        }
        break;

      case FASE_LIBERANDO:
        // Demanda já está em status 1, mas o Arduino não começou a dosar.
        if (st == "DESARMADO" || st == "CANCELADO" || st == "STANDBY") {
          volumeDosado = 0.0;
          iniciarCancelamento("Arduino saiu da espera antes de aceitar a liberacao");
        }
        break;

      case FASE_EM_DOSAGEM:
        if (st == "CANCELADO") {
          iniciarCancelamento("ciclo interrompido no equipamento");
        } else if (st == "STANDBY") {
          if (pesoFinalRecebido) {
            Serial.println("Ciclo mecanico concluido no fim de curso inferior.");
            iniciarTentativasApi(FASE_FINALIZANDO);
          } else {
            iniciarCancelamento("STANDBY sem peso final");
          }
        }
        // EMERGENCIA: aguarda o Arduino informar CANCELADO/STANDBY ao liberar o botão.
        break;

      default:
        break;
    }
    return;
  }

  if (linha.length() > 0) {
    Serial.print("UART RX <- mensagem nao reconhecida: ");
    Serial.println(linha);
  }
}

void lerUARTArduino() {
  while (serialArduino.available()) {
    char c = (char)serialArduino.read();
    if (c == '\r') continue;
    if (c == '\n') {
      bufferUART.trim();
      if (bufferUART.length() > 0) {
        processarLinhaArduino(bufferUART);
      }
      bufferUART = "";
    } else if (bufferUART.length() < 48) {
      bufferUART += c;
    }
  }
}

// Demanda armada foi excluída/alterada na web antes da liberação.
void desarmarArduino() {
  Serial.printf("Demanda #%d nao esta mais pendente na web; desarmando o Arduino.\n", idDemanda);
  enviarArduino("DESARMA");
  resetarCiclo();
}

// ---------------------------------------------------------------------------
// SETUP / LOOP
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(9600);        // Monitor do PC
  serialArduino.begin(4800); // UART com Arduino em velocidade reduzida
  bufferUART.reserve(48);
  delay(200);
  Serial.println();
  Serial.println("ESP: iniciando; conectando ao Wi-Fi");

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.print("\nWiFi Conectado! IP do ESP: ");
  Serial.println(WiFi.localIP());
  Serial.print("API: ");
  Serial.println(getUrl);
}

void loop() {
  lerUARTArduino();

  // Sinal de vida no Monitor Serial
  static unsigned long ultimoSinalVida = 0;
  if (millis() - ultimoSinalVida >= 10000) {
    ultimoSinalVida = millis();
    if (idDemanda > 0) {
      Serial.printf("ESP vivo | fase=%s | demanda=#%d (%.2f L) | WiFi=%s\n", nomeFase(fase),
                    idDemanda, volumeDesejado,
                    WiFi.status() == WL_CONNECTED ? "conectado" : "DESCONECTADO");
    } else {
      Serial.printf("ESP vivo | fase=%s | sem demanda | WiFi=%s | IP=%s\n", nomeFase(fase),
                    WiFi.status() == WL_CONNECTED ? "conectado" : "DESCONECTADO",
                    WiFi.localIP().toString().c_str());
    }
  }

  const bool podeUsarApi = WiFi.status() == WL_CONNECTED;

  switch (fase) {
    case FASE_OCIOSO:
      if (podeUsarApi && podeConsultar()) {
        marcarConsulta();
        int id = 0;
        float volume = 0.0;
        if (buscarDemandaPendente(id, volume)) {
          idDemanda = id;
          volumeDesejado = volume;
          Serial.printf("Demanda encontrada: #%d | %.2f L; armando o Arduino.\n", id, volume);
          inicioEsperaAck = millis();
          mudarFase(FASE_ARMANDO);
          enviarArduino(comandoReferencia());
        }
      }
      break;

    case FASE_ARMANDO:
      if (millis() - inicioEsperaAck >= TIMEOUT_ACK_MS) {
        Serial.println("AVISO: Arduino nao confirmou a demanda em 30 s (fora de STANDBY ou UART sem resposta).");
        resetarCiclo(); // tenta de novo na próxima consulta
      } else if (millis() - ultimoEnvio >= INTERVALO_REENVIO_MS) {
        enviarArduino(comandoReferencia());
      }
      break;

    case FASE_ARMADO:
      // Confere se a demanda continua pendente (pode ter sido excluída na web).
      if (podeUsarApi && podeConsultar()) {
        marcarConsulta();
        SituacaoDemanda s = consultarSituacao(idDemanda);
        if (s == DEMANDA_SUMIU) {
          desarmarArduino();
        }
      }
      break;

    case FASE_AGUARDANDO_INICIAR:
      if (podeUsarApi && podeConsultar()) {
        marcarConsulta();
        SituacaoDemanda s = consultarSituacao(idDemanda);
        if (s == DEMANDA_SUMIU) {
          desarmarArduino();
        } else if (s == DEMANDA_INICIADA) {
          Serial.printf("\"Iniciar\" clicado na demanda #%d; liberando a dosagem.\n", idDemanda);
          // Assume a demanda ANTES de abrir a válvula: a partir daqui a web não cancela mais.
          ResultadoApi r = atualizarStatus(idDemanda, 1, pesoInicial, 0.0);
          if (r == API_OK) {
            volumeDosado = 0.0;
            pesoFinalRecebido = false;
            inicioEsperaAck = millis();
            mudarFase(FASE_LIBERANDO);
            enviarArduino("LIB");
          } else {
            Serial.println("Demanda nao foi assumida (cancelada na web ou falha); continuando a espera.");
          }
        }
      }
      break;

    case FASE_LIBERANDO:
      if (millis() - inicioEsperaAck >= TIMEOUT_ACK_MS) {
        volumeDosado = 0.0;
        iniciarCancelamento("Arduino nao confirmou a liberacao em 30 s");
      } else if (millis() - ultimoEnvio >= INTERVALO_REENVIO_MS) {
        enviarArduino("LIB");
      }
      break;

    case FASE_EM_DOSAGEM:
      // Avança por mensagens do Arduino. Se a dosagem começou pelo botão SUBIR,
      // grava aqui o status 1 (em andamento) com o peso inicial.
      if (inicioLocalPendente && podeUsarApi &&
          (primeiraTentativaApi || millis() - ultimaTentativaApi >= INTERVALO_RETRY_INICIO_MS)) {
        primeiraTentativaApi = false;
        ultimaTentativaApi = millis();
        ResultadoApi r = atualizarStatus(idDemanda, 1, pesoInicial, 0.0);
        if (r == API_OK) {
          inicioLocalPendente = false;
        } else if (r == API_DEFINITIVO) {
          inicioLocalPendente = false;
          Serial.printf("AVISO: API recusou o inicio da demanda #%d (excluida na web?).\n", idDemanda);
        }
      }
      break;

    case FASE_FINALIZANDO:
    case FASE_CANCELANDO: {
      // O status 1 precisa estar gravado antes do 2 ou do 4.
      if (inicioLocalPendente) {
        if (podeUsarApi && millis() - ultimaTentativaApi >= INTERVALO_RETRY_INICIO_MS) {
          ultimaTentativaApi = millis();
          ResultadoApi r = atualizarStatus(idDemanda, 1, pesoInicial, 0.0);
          if (r == API_OK) {
            inicioLocalPendente = false;
            primeiraTentativaApi = true;
          } else if (r == API_DEFINITIVO) {
            Serial.printf("Demanda #%d: API recusou o inicio; ciclo encerrado no ESP.\n", idDemanda);
            resetarCiclo();
          }
        }
        break;
      }

      const unsigned long intervalo =
          (fase == FASE_FINALIZANDO) ? INTERVALO_RETRY_FINAL_MS : INTERVALO_RETRY_CANCEL_MS;
      if (podeUsarApi &&
          (primeiraTentativaApi || millis() - ultimaTentativaApi >= intervalo)) {
        primeiraTentativaApi = false;
        ultimaTentativaApi = millis();

        ResultadoApi r = (fase == FASE_FINALIZANDO)
            ? atualizarStatus(idDemanda, 2, pesoFinal, 0.0)
            : atualizarStatus(idDemanda, 4, 0.0, volumeDosado);

        if (r == API_OK) {
          Serial.printf("Demanda #%d %s.\n", idDemanda,
                        fase == FASE_FINALIZANDO ? "concluida (status 2)" : "cancelada (status 4)");
          resetarCiclo();
        } else if (r == API_DEFINITIVO) {
          Serial.printf("Demanda #%d: API recusou a atualizacao definitivamente; ciclo encerrado no ESP.\n",
                        idDemanda);
          resetarCiclo();
        } else {
          Serial.println("Nova tentativa em instantes.");
        }
      }
      break;
    }
  }

  delay(10); // Mantém Wi-Fi e watchdog do ESP atendidos
}
