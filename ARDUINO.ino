#include <SoftwareSerial.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <HX711.h>
#include <avr/wdt.h>

// ============================================================================
// CONFIGURAÇÕES DE HARDWARE E PINOS
// ============================================================================

// Display LCD I2C (Endereço 0x27, 16 colunas x 2 linhas)
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Comunicação com ESP8266 (RX=10, TX=11)
SoftwareSerial serialESP(10, 11);

// Pinos dos Sensores e Atuadores (pinagem validada em campo)
// OBSERVACOES DE LIGACAO:
//  - LCD I2C: SDA no A4 e SCL no A5 (fixos no UNO). Botoes no A1/A0.
//  - Motor (ponte H): subir no D3 (Timer2) e descer no D6 (Timer0, o mesmo da
//    válvula no D5). Os dois em ~976 Hz.
//  - Sensor de tombamento BAIXO no D13: o bootloader pisca o D13 no reset, então
//    a leitura dele não vale durante o boot (o sketch só lê depois do setup).
const int pinSensorVazao       = 9;   // Sensor de vazão
const int pinValvula           = 5;   // Atuador PWM da válvula
const int pinFimCursoInferior  = 7;   // Fim de curso inferior, ativo em LOW
const int pinFimCursoSuperior  = 8;   // Fim de curso superior, ativo em LOW
const int pinSensorBarril      = 4;   // Sensor de Presença do Barril, ativo em LOW
const int pinSensorBarrilBaixo = 13;  // Tombamento BAIXO: barril virado pra baixo (tombado, dosando)
const int pinSensorBarrilCima  = 12;  // Tombamento CIMA: barril virado pra cima (destombado)
const int pinMotorSubir        = 3;   // Driver Motor Subida (PWM, Timer2)
const int pinMotorDescer       = 6;   // Driver Motor Descida (PWM, Timer0)

// PWM dos motores (0-255): rampa de partida de 0 até o máximo em RAMPA_MOTOR_MS.
// A parada (fim de curso, emergência, soltar botão) é sempre imediata.
const uint8_t PWM_MOTOR_SUBIR  = 255;
const uint8_t PWM_MOTOR_DESCER = 255;
const unsigned long RAMPA_MOTOR_MS = 500;

// Pinos analógicos e botoeira
const int pinBotaoEmergencia   = 2;   // Botão de Emergência (NC/NO)
const int pinBotaoSubir        = A1;  // Botão Manual Subir (barril pra cima)
const int pinBotaoDescer       = A0;  // Botão Manual Descer (barril pra baixo)

// Célula de carga
const int pinHX711DT           = A3;
const int pinHX711SCK          = A2;
const float FATOR_CALIBRACAO_CELULA = 105.4;
HX711 escala;

// ============================================================================
// DEFINIÇÃO DOS ESTADOS DO GRAFCET
// ============================================================================
#define ESTADO_STANDBY       1
#define ESTADO_SOBE_BARRIL   2
#define ESTADO_TOMBAMENTO    3
#define ESTADO_PESANDO       4
#define ESTADO_DOSAGEM       5
#define ESTADO_FINALIZACAO   6
#define ESTADO_DESCE_BARRIL  7
#define ESTADO_MANUAL_SUBIDA 8
#define ESTADO_MANUAL_DESCIDA 9
#define ESTADO_AGUARDA_LIBERACAO 10 // Pesado e tombado; válvula fechada até o "Iniciar" na web
#define ESTADO_EMERGENCIA    99

int estadoAtual = ESTADO_STANDBY;
int estadoAnterior = 0; // Força atualização inicial da IHM/LCD

// ============================================================================
// CONFIGURAÇÕES DE DOSAGEM
// ============================================================================
const float PULSOS_POR_LITRO = 450.0;
const unsigned long TEMPO_PESAGEM_MS = 5000;

// TESTE: com 1, a dosagem abre a válvula por TEMPO_DOSAGEM_TESTE_MS e considera
// o setpoint atingido (controle PI desligado). Com 0, usa o sensor de vazão (D9).
#define TESTE_SEM_SENSOR_VAZAO 0
const unsigned long TEMPO_DOSAGEM_TESTE_MS = 3000;
// A dosagem termina só pelo volume medido no sensor de vazão (sem limite de tempo).
unsigned long inicioDosagem = 0; // usado apenas para registrar a duração no log
const unsigned long INTERVALO_REAVISO_LIBERACAO_MS = 15000; // Reenvia PIN/STS ao ESP enquanto aguarda

// ============================================================================
// VARIÁVEIS DE DOSAGEM E CONTROLADOR PID
// ============================================================================
// referenciaDemandaAtiva = equipamento "armado" com uma demanda (REF recebido do ESP).
// dosagemLiberada       = usuário clicou "Iniciar" na web e o ESP enviou LIB.
bool dosagemLiberada = false;
bool desarmeSolicitado = false; // ESP pediu DESARMA (demanda excluída/alterada na web)
bool cicloAbortado = false;
unsigned long ultimoAvisoLiberacao = 0;
bool telemetriaFinalEnviada = false;
bool sensorCimaAcionadoAposDosagem = false;
bool paradaRemotaAtiva = false;
bool referenciaDemandaAtiva = false;
volatile int pulsovazao = 0;
bool nivelAnteriorSensorVazaoAlto = false;
float volumeAtual = 0.0;
float setpointVolume = 0.0;
unsigned long lastSampleTime = 0;

enum TipoPesagem { PESAGEM_INICIAL, PESAGEM_FINAL };
TipoPesagem pesagemAtiva = PESAGEM_INICIAL;
float pesoInicial = 0.0;
float pesoFinal = 0.0;
bool pesoInicialEnviado = false;
bool pesoFinalEnviado = false;
float pesoLeituraAtual = 0.0;
float deltaContagensAtual = 0.0;
bool pesoLeituraDisponivel = false;
float somaPesoPesagem = 0.0;
uint16_t leiturasPesoPesagem = 0;
bool erroSemLeituraPesagemReportado = false;
unsigned long inicioPesagem = 0;
unsigned long ultimaAtualizacaoLCDPesagem = 0;

// Buffer Estático de Comunicação (Prevenção de Fragmentação de Memória RAM)
char bufferTX[24];
char bufferRXUART[32];
uint8_t tamanhoRXUART = 0;
bool overflowRXUART = false;

// Parâmetros do Controlador PI/PID
float r = 5.0;            // Referência de vazão desejada (L/min)
float y = 0.0;            // Vazão medida
float e = 0.0;            // Erro de controle
float Kp = 2.8407;        // Ganho Proporcional
float u = 0.0;            // Sinal de controle
float Ti = 500.0;         // Tempo de amostragem em ms
float upwm = 0.0;
float u_anterior = 0.0;
float e_anterior = 0.0;

void registrarPulsoVazao() {
  const bool nivelAtualAlto = digitalRead(pinSensorVazao) == HIGH;
  if (nivelAtualAlto && !nivelAnteriorSensorVazaoAlto) {
    pulsovazao++;
  }
  nivelAnteriorSensorVazaoAlto = nivelAtualAlto;
}

// ---- Motor zerado logo no boot ----
// Roda na seção .init3, antes dos construtores globais (LCD, HX711, Serial) e
// do setup(): coloca D3 (PD3) e D6 (PD6) como saída em LOW o mais cedo possível
// depois do reset/gravação. Durante o bootloader os pinos ficam flutuando e só
// resistores de pull-down (10k para o GND) nas entradas da ponte H garantem 0.
void zerarMotorNoBoot() __attribute__((naked, used, section(".init3")));
void zerarMotorNoBoot() {
  PORTD &= ~(_BV(PD3) | _BV(PD6));
  DDRD |= _BV(PD3) | _BV(PD6);
}

// ---- Motor da ponte H com rampa de partida ----
// sentidoMotor: 0 = parado, 1 = subindo, -1 = descendo.
int8_t sentidoMotor = 0;
unsigned long inicioRampaMotor = 0;

void pararMotor() {
  sentidoMotor = 0;
  analogWrite(pinMotorSubir, 0);
  analogWrite(pinMotorDescer, 0);
}

// Chamar a cada loop enquanto o movimento estiver ativo: a rampa recomeça do
// zero quando o motor estava parado ou mudou de sentido.
void acionarMotor(int8_t sentido) {
  if (sentido != sentidoMotor) {
    analogWrite(pinMotorSubir, 0);
    analogWrite(pinMotorDescer, 0);
    sentidoMotor = sentido;
    inicioRampaMotor = millis();
  }

  const uint8_t pwmMax = sentido > 0 ? PWM_MOTOR_SUBIR : PWM_MOTOR_DESCER;
  const unsigned long t = millis() - inicioRampaMotor;
  const uint8_t pwm = t >= RAMPA_MOTOR_MS
                          ? pwmMax
                          : (uint8_t)((unsigned long)pwmMax * t / RAMPA_MOTOR_MS);

  if (sentido > 0) {
    analogWrite(pinMotorDescer, 0);
    analogWrite(pinMotorSubir, pwm);
  } else {
    analogWrite(pinMotorSubir, 0);
    analogWrite(pinMotorDescer, pwm);
  }
}

// Desliga todos os atuadores com segurança
void desligarTudo() {
  pararMotor();
  analogWrite(pinValvula, 0);
}

const char* nomeEstado(int estado) {
  switch (estado) {
    case ESTADO_STANDBY: return "STANDBY";
    case ESTADO_SOBE_BARRIL: return "SOBE_BARRIL";
    case ESTADO_TOMBAMENTO: return "TOMBAMENTO";
    case ESTADO_PESANDO: return "PESANDO";
    case ESTADO_DOSAGEM: return "DOSAGEM";
    case ESTADO_FINALIZACAO: return "FINALIZACAO";
    case ESTADO_DESCE_BARRIL: return "DESCE_BARRIL";
    case ESTADO_MANUAL_SUBIDA: return "MANUAL_SUBIDA";
    case ESTADO_MANUAL_DESCIDA: return "MANUAL_DESCIDA";
    case ESTADO_AGUARDA_LIBERACAO: return "AGUARDA_LIBERACAO";
    case ESTADO_EMERGENCIA: return "EMERGENCIA";
    default: return "INICIALIZANDO";
  }
}

void enviarStatus(const char* status) {
  snprintf(bufferTX, sizeof(bufferTX), "%s", status);
  serialESP.println(bufferTX);
  Serial.print(F("UART TX -> "));
  Serial.println(bufferTX);
}

void imprimirLinhaLCD(uint8_t linha, const char* texto) {
  lcd.setCursor(0, linha);
  uint8_t coluna = 0;
  while (coluna < 16 && texto[coluna] != '\0') {
    lcd.print(texto[coluna++]);
  }
  while (coluna++ < 16) {
    lcd.print(' ');
  }
}

// ============================================================================
// RETORNA AO STANDBY SEM REINICIAR O ARDUINO
// ============================================================================
void retornarParaStandby() {
  desligarTudo();

  if (referenciaDemandaAtiva && dosagemLiberada && !pesoFinalEnviado) {
    // Ciclo interrompido depois da liberação e antes do peso final:
    // informa ao ESP quanto foi dosado para a API devolver o restante ao barril.
    serialESP.print(F("VOL:"));
    serialESP.println(volumeAtual, 2);
    Serial.print(F("UART TX -> VOL:"));
    Serial.println(volumeAtual, 2);
    enviarStatus("STS:CANCELADO");
  } else if (referenciaDemandaAtiva && !dosagemLiberada) {
    // Estava armado mas nada foi dosado: o ESP volta a buscar a demanda e rearma.
    enviarStatus("STS:DESARMADO");
  }

  // Reseta variáveis do processo
  dosagemLiberada = false;
  desarmeSolicitado = false;
  cicloAbortado = false;
  telemetriaFinalEnviada = false;
  sensorCimaAcionadoAposDosagem = false;
  volumeAtual = 0.0;
  setpointVolume = 0.0;
  pulsovazao = 0;
  u_anterior = 0.0;
  e_anterior = 0.0;
  referenciaDemandaAtiva = false;
  pesoInicialEnviado = false;
  pesoFinalEnviado = false;
  pesoInicial = 0.0;
  pesoFinal = 0.0;
  pesoLeituraAtual = 0.0;
  pesoLeituraDisponivel = false;
  somaPesoPesagem = 0.0;
  leiturasPesoPesagem = 0;
  erroSemLeituraPesagemReportado = false;
  inicioPesagem = 0;
  ultimaAtualizacaoLCDPesagem = 0;
  
  // Altera estado
  estadoAtual = ESTADO_STANDBY;
  
  // Notifica o ESP8266 e Monitor Serial
  enviarStatus("STS:STANDBY");
  Serial.println(F("SISTEMA: Retorno ao STANDBY executado"));
}

// Abre a válvula e entra em DOSAGEM. Chamado pelo LIB da web ou por um pulso
// no botão SUBIR enquanto o barril está pesado aguardando a liberação.
void iniciarDosagem() {
  dosagemLiberada = true;
  volumeAtual = 0.0;
  pulsovazao = 0;
  u_anterior = 0.0;
  e_anterior = 0.0;
  lastSampleTime = millis();
  inicioDosagem = millis();
  estadoAtual = ESTADO_DOSAGEM;
}

// REF repetido: o ESP so reenvia quando nao recebeu o ACK. As repeticoes sao
// respondidas em silencio e resumidas a cada 30 s (ver loop).
unsigned int refRepetidos = 0;
unsigned long inicioJanelaRefRepetido = 0;
bool avisoRefRepetidoMostrado = false;

void processarComandoESP(const char* comando) {
  if (strncmp(comando, "REF:", 4) == 0 && referenciaDemandaAtiva) {
    float referenciaRepetida = atof(comando + 4);
    if (referenciaRepetida > 0.0 && fabs(referenciaRepetida - setpointVolume) <= 0.01) {
      serialESP.print(F("ACK:REF="));
      serialESP.println(setpointVolume, 2);
      if (!avisoRefRepetidoMostrado) {
        Serial.println(F("DEMANDA: REF repetido; ACK reenviado (proximas repeticoes ficam silenciosas)."));
        avisoRefRepetidoMostrado = true;
      }
      if (refRepetidos == 0) inicioJanelaRefRepetido = millis();
      refRepetidos++;
      return;
    }
  }

  Serial.print(F("UART RX <- "));
  Serial.println(comando);

  if (strncmp(comando, "REF:", 4) == 0) {
    float novaReferencia = atof(comando + 4);
    if (novaReferencia <= 0.0) {
      Serial.println(F("DEMANDA: rejeitada; volume invalido."));
      return;
    }

    if (referenciaDemandaAtiva) {
      Serial.println(F("DEMANDA: rejeitada; outra demanda ainda esta ativa."));
      return;
    }

    if (estadoAtual != ESTADO_STANDBY ||
        digitalRead(pinBotaoEmergencia) == HIGH) {
      Serial.println(F("DEMANDA: rejeitada; sistema fora de STANDBY ou em emergencia."));
      return;
    }

    // Arma o equipamento: SUBIR passa a iniciar o ciclo automático.
    avisoRefRepetidoMostrado = false;
    refRepetidos = 0;
    setpointVolume = novaReferencia;
    referenciaDemandaAtiva = true;
    dosagemLiberada = false;
    desarmeSolicitado = false;
    volumeAtual = 0.0;
    pulsovazao = 0;
    u_anterior = 0.0;
    e_anterior = 0.0;
    telemetriaFinalEnviada = false;

    serialESP.print(F("ACK:REF="));
    serialESP.println(setpointVolume, 2);
    Serial.print(F("UART TX -> ACK:REF="));
    Serial.println(setpointVolume, 2);
    Serial.println(F("DEMANDA: aceita; aguardando barril presente, botao SUBIR e emergencia liberada."));
  } else if (strcmp(comando, "LIB") == 0) {
    // "Iniciar" clicado na web: só abre a válvula com o barril tombado e pesado.
    if (estadoAtual == ESTADO_DOSAGEM && dosagemLiberada) {
      serialESP.println(F("ACK:LIB"));
      Serial.println(F("UART TX -> ACK:LIB (repetido)"));
      return;
    }
    if (estadoAtual != ESTADO_AGUARDA_LIBERACAO || !referenciaDemandaAtiva ||
        digitalRead(pinBotaoEmergencia) == HIGH) {
      Serial.println(F("LIB: rejeitada; equipamento nao esta aguardando liberacao."));
      return;
    }

    serialESP.println(F("ACK:LIB"));
    Serial.println(F("UART TX -> ACK:LIB"));
    Serial.println(F("DEMANDA: liberada pela web; iniciando dosagem."));
    iniciarDosagem();
  } else if (strcmp(comando, "DESARMA") == 0) {
    // Demanda excluída/alterada na web antes da liberação.
    if (dosagemLiberada) {
      Serial.println(F("DESARMA: ignorado; dosagem ja liberada."));
    } else if (estadoAtual == ESTADO_STANDBY) {
      referenciaDemandaAtiva = false;
      setpointVolume = 0.0;
      serialESP.println(F("ACK:DESARMA"));
      Serial.println(F("DESARMA: equipamento desarmado."));
    } else if (referenciaDemandaAtiva) {
      // Em movimento/pesagem: cancela ao chegar na espera da liberação.
      desarmeSolicitado = true;
      serialESP.println(F("ACK:DESARMA"));
      Serial.println(F("DESARMA: ciclo sera cancelado antes de dosar."));
    }
  } else if (strcmp(comando, "STOP") == 0) {
    paradaRemotaAtiva = true;
    estadoAtual = ESTADO_EMERGENCIA;
    Serial.println(F("EMERGENCIA: Recebido comando STOP da Web/ESP"));
  } else if (strcmp(comando, "RESET") == 0) {
    if (digitalRead(pinBotaoEmergencia) == LOW) {
      paradaRemotaAtiva = false;
      retornarParaStandby(); // Envia STS:CANCELADO se havia demanda liberada
    } else {
      Serial.println(F("RESET: ignorado; emergencia fisica ativa."));
    }
  } else {
    Serial.println(F("UART RX: comando desconhecido; nenhum estado alterado."));
  }
}

// ============================================================================
// DIAGNÓSTICO: O QUE FALTA PARA A PRÓXIMA ETAPA
// ============================================================================
void itemPendencia(bool ok, const __FlashStringHelper* texto) {
  Serial.print(ok ? F("   [OK]    ") : F("   [FALTA] "));
  Serial.println(texto);
}

void imprimirPendencias(bool emergencia, bool sensorBarril, bool botaoSubir,
                        bool botaoDescer, bool fcInferior, bool fcSuperior,
                        bool sensorBaixo, bool sensorCima, bool superiorLiberado) {
  Serial.print(F(">> PROXIMA ETAPA | "));
  Serial.print(nomeEstado(estadoAtual));
  Serial.print(F(" -> "));

  switch (estadoAtual) {
    case ESTADO_STANDBY:
      if (!referenciaDemandaAtiva) {
        Serial.println(F("(sem demanda)"));
        Serial.println(F("   [FALTA] demanda da web: o ESP precisa enviar REF"));
        Serial.println(F("   (sem demanda, SUBIR/DESCER movem o barril em manual)"));
        return;
      }
      Serial.println(F("SOBE_BARRIL (ciclo automatico)"));
      Serial.print(F("   [OK]    demanda armada: "));
      Serial.print(setpointVolume, 2);
      Serial.println(F(" L"));
      itemPendencia(!emergencia, F("emergencia (D2) liberada"));
      itemPendencia(fcInferior, F("FC inferior (D7) acionado - barril embaixo"));
      // itemPendencia(sensorBarril, F("barril presente (D4)")); // requisito desativado
      itemPendencia(!fcSuperior, F("FC superior (D8) livre"));
      itemPendencia(botaoSubir, F("apertar botao SUBIR (A1)"));
      break;

    case ESTADO_SOBE_BARRIL:
      Serial.println(F("TOMBAMENTO"));
      itemPendencia(!emergencia, F("emergencia (D2) liberada"));
      itemPendencia(fcSuperior, F("FC superior (D8) acionado - barril no topo"));
      break;

    case ESTADO_TOMBAMENTO:
      Serial.println(F("PESANDO"));
      itemPendencia(!emergencia, F("emergencia (D2) liberada"));
      itemPendencia(sensorBaixo, F("sensor tombamento BAIXO (D13) acionado"));
      break;

    case ESTADO_AGUARDA_LIBERACAO:
      Serial.println(F("DOSAGEM"));
      Serial.print(F("   [OK]    peso inicial: "));
      Serial.print(pesoInicial, 2);
      Serial.println(F(" kg"));
      itemPendencia(!emergencia, F("emergencia (D2) liberada"));
      itemPendencia(false, F("pulso no botao SUBIR (A1) - ou \"Iniciar\" na web"));
      Serial.println(F("   (DESCER no equipamento cancela o ciclo sem dosar)"));
      break;

    case ESTADO_FINALIZACAO:
      Serial.println(F("DESCE_BARRIL"));
      itemPendencia(!emergencia, F("emergencia (D2) liberada"));
      itemPendencia(sensorCimaAcionadoAposDosagem,
                    F("destombar: CIMA (D12) acionado"));
      itemPendencia(!fcInferior, F("FC inferior (D7) livre"));
      itemPendencia(botaoDescer, F("apertar botao DESCER (A0)"));
      break;

    case ESTADO_DESCE_BARRIL:
      Serial.println(F("STANDBY (fim do ciclo)"));
      itemPendencia(!emergencia, F("emergencia (D2) liberada"));
      itemPendencia(superiorLiberado, F("FC superior (D8) soltar - barril saiu do topo"));
      itemPendencia(fcInferior, F("FC inferior (D7) acionado - barril embaixo"));
      break;

    case ESTADO_EMERGENCIA:
      Serial.println(F("STANDBY"));
      itemPendencia(!emergencia, F("soltar/rearmar botao de emergencia (D2)"));
      if (paradaRemotaAtiva) {
        itemPendencia(false, F("RESET pela web (parada remota STOP ativa)"));
      }
      break;

    default:
      Serial.println(F("-"));
      break;
  }
}

bool lerPesoAtual() {
  static bool avisoTimeoutHX711 = false;

  if (!escala.is_ready()) {
    return false;
  }

  float leituraBruta = escala.read(250);
  if (escala.getLastError() != HX711_OK) {
    if (!avisoTimeoutHX711) {
      Serial.println(F("HX711: timeout ao ler a balanca; pesagem mantida."));
      avisoTimeoutHX711 = true;
    }
    return false;
  }
  avisoTimeoutHX711 = false;

  // O fator de calibracao e expresso em contagens por grama.
  deltaContagensAtual = leituraBruta - escala.get_offset();
  float leitura = deltaContagensAtual /
                  FATOR_CALIBRACAO_CELULA / 1000.0;
  if (leitura < 0.0) leitura = 0.0;
  pesoLeituraAtual = leitura;
  pesoLeituraDisponivel = true;
  somaPesoPesagem += leitura;
  leiturasPesoPesagem++;
  return true;
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  const uint8_t causaReset = MCUSR;
  MCUSR = 0;
  wdt_disable();

  digitalWrite(pinMotorSubir, LOW);
  pinMode(pinMotorSubir, OUTPUT);
  digitalWrite(pinMotorDescer, LOW);
  pinMode(pinMotorDescer, OUTPUT);
  // Timer2 (D3) em fast PWM com prescaler 64: ~976 Hz, mesma frequência do
  // Timer0 (D5 válvula e D6 motor descer).
  TCCR2A = (TCCR2A & ~(_BV(WGM21) | _BV(WGM20))) | _BV(WGM21) | _BV(WGM20);
  TCCR2B = (TCCR2B & ~(_BV(WGM22) | _BV(CS22) | _BV(CS21) | _BV(CS20))) | _BV(CS22);
  analogWrite(pinMotorSubir, 0);
  analogWrite(pinMotorDescer, 0);
  digitalWrite(pinValvula, LOW);
  pinMode(pinValvula, OUTPUT);
  analogWrite(pinValvula, 0);

  Serial.begin(9600);
  Serial.print(F("RESET MCUSR=0x"));
  Serial.println(causaReset, HEX);
  if (causaReset & _BV(WDRF)) {
    Serial.println(F("RESET: watchdog"));
  }
  if (causaReset & _BV(BORF)) {
    Serial.println(F("RESET: queda de tensao"));
  }
  if (causaReset & _BV(EXTRF)) {
    Serial.println(F("RESET: externo"));
  }
  if (causaReset & _BV(PORF)) {
    Serial.println(F("RESET: ligamento"));
  }

  escala.begin(pinHX711DT, pinHX711SCK);
  escala.set_scale(FATOR_CALIBRACAO_CELULA);
  escala.wait_ready_retry(10, 50);
  escala.tare(20);

  serialESP.begin(4800);
  // Fecha qualquer lixo na linha TX (D11) gerado no reset,
  // para não grudar na primeira mensagem válida enviada ao ESP.
  serialESP.println();

  // Display LCD
  lcd.init();
  lcd.backlight();
  delay(100);
  lcd.clear();
  lcd.home();
  imprimirLinhaLCD(0, "SISTEMA OK");
  imprimirLinhaLCD(1, "CELULA CARGA");
  delay(1000);

  Serial.print(F("CELULA: tara concluida; fator="));
  Serial.print(FATOR_CALIBRACAO_CELULA, 1);
  Serial.print(F(" contagens/g | tara="));
  Serial.print(escala.get_offset());
  Serial.println(F(" contagens"));

  // Configuração das Entradas com Pull-Up Interno
  pinMode(pinFimCursoInferior, INPUT_PULLUP);
  pinMode(pinFimCursoSuperior, INPUT_PULLUP);
  pinMode(pinSensorBarril, INPUT_PULLUP);
  pinMode(pinSensorBarrilBaixo, INPUT_PULLUP);
  pinMode(pinSensorBarrilCima, INPUT_PULLUP);
  pinMode(pinBotaoEmergencia, INPUT_PULLUP);
  pinMode(pinBotaoSubir, INPUT_PULLUP);
  pinMode(pinBotaoDescer, INPUT_PULLUP);
  pinMode(pinSensorVazao, INPUT_PULLUP);

  nivelAnteriorSensorVazaoAlto = digitalRead(pinSensorVazao) == HIGH;

  desligarTudo();
  Serial.println(F("ARDUINO: Pronto para receber comandos via UART ESP."));
  wdt_enable(WDTO_4S);
}

// ============================================================================
// LOOP PRINCIPAL
// ============================================================================
void loop() {
  wdt_reset();
  static bool avisoAguardandoSensorCima = false;
  static bool subirSoltoNaLiberacao = false;           // pulso SUBIR = iniciar dosagem
  static unsigned long inicioPulsoSubirLiberacao = 0;
  static bool avisoFimCursoSuperiorNaPartida = false;
  // Descida automática: só encerra depois de ver o FC superior soltar e o FC inferior
  // ficar acionado de forma estável (filtra pulsos falsos ao ligar o motor/relé).
  static bool superiorLiberadoNaDescida = false;
  static unsigned long inicioInferiorAtivoNaDescida = 0;
  static unsigned long inicioDestombado = 0; // filtro do destombamento na FINALIZACAO

  registrarPulsoVazao();

  // 1. LEITURA UART SEM BLOQUEAR A MÁQUINA DE ESTADOS
  while (serialESP.available()) {
    char caractere = (char)serialESP.read();

    if (caractere == '\r') {
      continue;
    }

    if (caractere == '\n') {
      if (overflowRXUART) {
        Serial.println(F("UART RX: linha excedeu o buffer e foi descartada."));
      } else if (tamanhoRXUART > 0) {
        bufferRXUART[tamanhoRXUART] = '\0';
        char* comando = bufferRXUART;
        while (*comando != '\0') {
          uint8_t caractere = (uint8_t)*comando;
          if (caractere >= 0x20 && caractere <= 0x7E) {
            break;
          }
          comando++;
        }
        if (comando != bufferRXUART) {
          Serial.println(F("UART RX: prefixo nao imprimivel descartado."));
        }
        if (*comando != '\0') {
          processarComandoESP(comando);
        } else {
          Serial.println(F("UART RX: linha sem comando valido; descartada."));
        }
      }
      tamanhoRXUART = 0;
      overflowRXUART = false;
    } else if (tamanhoRXUART < sizeof(bufferRXUART) - 1) {
      bufferRXUART[tamanhoRXUART++] = caractere;
    } else {
      overflowRXUART = true;
    }
  }

  // 2. LEITURA DE SENSORES E BOTÕES
  bool emergencia       = (digitalRead(pinBotaoEmergencia) == HIGH); // Trava física ativada
  bool sensorBarril     = (digitalRead(pinSensorBarril) == LOW);
  bool botaoSubir       = (digitalRead(pinBotaoSubir) == LOW);
  bool botaoDescer      = (digitalRead(pinBotaoDescer) == LOW);
  bool fimCursoInferiorAtivo = (digitalRead(pinFimCursoInferior) == LOW);
  bool fimCursoSuperiorAtivo = (digitalRead(pinFimCursoSuperior) == LOW);
  bool sensorBarrilBaixo= (digitalRead(pinSensorBarrilBaixo) == HIGH);
  bool sensorBarrilCima = (digitalRead(pinSensorBarrilCima) == HIGH);

  // Recuperação obrigatória: ao soltar o comando, os dois motores ficam
  // imediatamente desligados e o sistema volta ao modo seguro STANDBY.
  if ((estadoAtual == ESTADO_MANUAL_SUBIDA && !botaoSubir) ||
      (estadoAtual == ESTADO_MANUAL_DESCIDA && !botaoDescer)) {
    desligarTudo();
    estadoAtual = ESTADO_STANDBY;
  }

  // Interrupção por Emergência
  if (emergencia) {
    paradaRemotaAtiva = false;
    estadoAtual = ESTADO_EMERGENCIA;
  }

  // Partida do ciclo automático: barril embaixo (fim de curso inferior).
  // Requisito do sensor de presença do barril (D4) desativado a pedido:
  // bool condicoesPartida = fimCursoInferiorAtivo && sensorBarril;
  bool condicoesPartida = fimCursoInferiorAtivo;

  // 3. MÁQUINA DE ESTADOS (GRAFCET)
  switch (estadoAtual) {

    case ESTADO_STANDBY:
      desligarTudo();

      if (!emergencia && botaoSubir) {
        // Com demanda armada pelo ESP, SUBIR inicia o ciclo automático
        // (sobe, tomba, pesa e aguarda o "Iniciar" na web). Sem demanda, é manual.
        if (referenciaDemandaAtiva) {
          if (!condicoesPartida) {
            if (!avisoFimCursoSuperiorNaPartida) {
              Serial.print(F("SUBIDA AUTOMATICA BLOQUEADA: requer fim de curso inferior | D7 inferior="));
              Serial.print(fimCursoInferiorAtivo ? F("ACIONADO") : F("LIVRE"));
              Serial.print(F(" | D4 barril="));
              Serial.println(sensorBarril ? F("PRESENTE") : F("AUSENTE"));
              avisoFimCursoSuperiorNaPartida = true;
            }
          } else if (fimCursoSuperiorAtivo) {
            if (!avisoFimCursoSuperiorNaPartida) {
              Serial.println(F("SUBIDA AUTOMATICA BLOQUEADA: fim de curso superior acionado antes da subida."));
              Serial.print(F("ENTRADAS: D7 inferior="));
              Serial.print(fimCursoInferiorAtivo ? F("ACIONADO") : F("LIVRE"));
              Serial.print(F(" | D8 superior="));
              Serial.print(fimCursoSuperiorAtivo ? F("ACIONADO") : F("LIVRE"));
              Serial.print(F(" | D13 sensor baixo="));
              Serial.print(sensorBarrilBaixo ? F("ACIONADO") : F("LIVRE"));
              Serial.print(F(" | D12 sensor cima="));
              Serial.println(sensorBarrilCima ? F("ACIONADO") : F("LIVRE"));
              avisoFimCursoSuperiorNaPartida = true;
            }
          } else {
            Serial.println(F("CICLO AUTOMATICO: demanda armada, fim de curso inferior e SUBIR pressionado."));
            cicloAbortado = false;
            estadoAtual = ESTADO_SOBE_BARRIL;
          }
        } else if (!fimCursoSuperiorAtivo) {
          // Movimento manual por botão físico (segurar), sem demanda armada.
          estadoAtual = ESTADO_MANUAL_SUBIDA;
        } else if (!avisoFimCursoSuperiorNaPartida) {
          Serial.println(F("SUBIDA MANUAL BLOQUEADA: fim de curso superior (D8) acionado."));
          avisoFimCursoSuperiorNaPartida = true;
        }
      } else if (!emergencia && botaoDescer) {
        if (!fimCursoInferiorAtivo) {
          estadoAtual = ESTADO_MANUAL_DESCIDA;
        }
      } else {
        avisoFimCursoSuperiorNaPartida = false;
      }
      break;

    case ESTADO_MANUAL_SUBIDA:
      if (emergencia || !botaoSubir || botaoDescer || fimCursoSuperiorAtivo) {
        pararMotor();
        estadoAtual = ESTADO_STANDBY;
      } else {
        acionarMotor(1);
      }
      break;

    case ESTADO_MANUAL_DESCIDA:
      if (emergencia || !botaoDescer || botaoSubir || fimCursoInferiorAtivo) {
        pararMotor();
        estadoAtual = ESTADO_STANDBY;
      } else {
        acionarMotor(-1);
      }
      break;

    case ESTADO_SOBE_BARRIL:
      // O limite superior interrompe a subida e libera a etapa seguinte.
      if (emergencia || fimCursoSuperiorAtivo) {
        pararMotor();
        if (fimCursoSuperiorAtivo && !emergencia) {
          estadoAtual = ESTADO_TOMBAMENTO;
        }
      } else {
        acionarMotor(1);
      }
      break;

    case ESTADO_TOMBAMENTO:
      pararMotor();

      // O tombamento e confirmado apenas pelo sensor BAIXO (D13) acionado.
      if (sensorBarrilBaixo && !emergencia) {
        pesagemAtiva = PESAGEM_INICIAL;
        pesoInicialEnviado = false;
        pesoLeituraAtual = 0.0;
        pesoLeituraDisponivel = false;
        somaPesoPesagem = 0.0;
        leiturasPesoPesagem = 0;
        erroSemLeituraPesagemReportado = false;
        inicioPesagem = millis();
        ultimaAtualizacaoLCDPesagem = 0;
        estadoAtual = ESTADO_PESANDO;

      }
      // O que falta para avançar aparece no bloco "PROXIMA ETAPA" (fim do loop).
      break;

    case ESTADO_PESANDO: {
      lerPesoAtual();

      if (millis() - ultimaAtualizacaoLCDPesagem >= 250) {
        ultimaAtualizacaoLCDPesagem = millis();
        unsigned long tempoDecorrido = millis() - inicioPesagem;
        unsigned long segundos = tempoDecorrido / 1000;
        if (segundos > TEMPO_PESAGEM_MS / 1000) {
          segundos = TEMPO_PESAGEM_MS / 1000;
        }

        imprimirLinhaLCD(0, pesagemAtiva == PESAGEM_INICIAL ? "INI PESANDO" : "FIN PESANDO");
        Serial.print(F("PESANDO | tempo="));
        Serial.print(segundos);
        if (pesoLeituraDisponivel) {
          char linhaTempoPeso[17];
          snprintf(linhaTempoPeso, sizeof(linhaTempoPeso), "%02lu:%02lu | %05.2fkg",
                   segundos / 60, segundos % 60, pesoLeituraAtual);
          imprimirLinhaLCD(1, linhaTempoPeso);
          Serial.print(F(" s | peso="));
          Serial.print(pesoLeituraAtual, 2);
          Serial.print(F(" kg | leituras no periodo="));
          Serial.print(leiturasPesoPesagem);
          Serial.print(F(" | delta="));
          Serial.print(deltaContagensAtual, 0);
          Serial.println(F(" contagens"));
        } else {
          imprimirLinhaLCD(1, "HX711 SEM LEITURA");
          Serial.println(F(" s | HX711 nao pronto; peso nao atualizado"));
        }
      }

      if (millis() - inicioPesagem >= TEMPO_PESAGEM_MS) {
        if (leiturasPesoPesagem == 0) {
          if (!erroSemLeituraPesagemReportado) {
            Serial.println(F("ERRO: HX711 sem leitura valida apos 5 s; pesagem nao avanca."));
            erroSemLeituraPesagemReportado = true;
          }
          break;
        }

        float pesoLido = somaPesoPesagem / leiturasPesoPesagem;
        if (pesagemAtiva == PESAGEM_INICIAL && !pesoInicialEnviado) {
          pesoInicial = pesoLido;
          pesoInicialEnviado = true;
          serialESP.print(F("PIN:"));
          serialESP.println(pesoInicial, 2);
          Serial.print(F("UART TX -> PIN:"));
          Serial.println(pesoInicial, 2);
          Serial.print(F("PESAGEM: media dos 5 s = "));
          Serial.print(pesoInicial, 3);
          Serial.println(F(" kg"));
          // Válvula continua fechada: a dosagem só começa com o REF enviado
          // pelo ESP depois do "Iniciar" na web.
          ultimoAvisoLiberacao = millis();
          estadoAtual = ESTADO_AGUARDA_LIBERACAO;
        } else if (pesagemAtiva == PESAGEM_FINAL && !pesoFinalEnviado) {
          pesoFinal = pesoLido;
          pesoFinalEnviado = true;
          serialESP.print(F("VOL:"));
          serialESP.println(volumeAtual, 2);
          Serial.print(F("UART TX -> VOL:"));
          Serial.println(volumeAtual, 2);
          serialESP.print(F("PFI:"));
          serialESP.println(pesoFinal, 2);
          Serial.print(F("UART TX -> PFI:"));
          Serial.println(pesoFinal, 2);
          Serial.print(F("PESAGEM: media dos 5 s = "));
          Serial.print(pesoFinal, 3);
          Serial.println(F(" kg"));
          sensorCimaAcionadoAposDosagem = false;
          avisoAguardandoSensorCima = false;
          estadoAtual = ESTADO_FINALIZACAO;
        }
      }
      break;
    }

    case ESTADO_AGUARDA_LIBERACAO:
      // Barril tombado e pesado; motores parados e válvula fechada.
      desligarTudo();

      // Reaviso periódico: se o ESP reiniciar, ele volta a saber que há barril aguardando.
      if (millis() - ultimoAvisoLiberacao >= INTERVALO_REAVISO_LIBERACAO_MS) {
        ultimoAvisoLiberacao = millis();
        serialESP.print(F("PIN:"));
        serialESP.println(pesoInicial, 2);
        enviarStatus("STS:AGUARDANDO");
      }

      // DESCER (no equipamento) ou DESARMA (demanda excluída na web) desiste do ciclo
      // sem dosar: segue o mesmo caminho de retorno da finalização.
      if ((botaoDescer || desarmeSolicitado) && !emergencia) {
        Serial.println(desarmeSolicitado
                           ? F("CICLO CANCELADO: demanda removida na web antes da liberacao.")
                           : F("CICLO CANCELADO no equipamento antes da liberacao."));
        enviarStatus("STS:CANCELADO");
        referenciaDemandaAtiva = false;
        desarmeSolicitado = false;
        setpointVolume = 0.0;
        cicloAbortado = true;
        sensorCimaAcionadoAposDosagem = false;
        avisoAguardandoSensorCima = false;
        estadoAtual = ESTADO_FINALIZACAO;
        break;
      }

      // Pulso no botão SUBIR inicia a dosagem sem esperar o "Iniciar" da web.
      // Exige soltar o botão depois de entrar no estado e pressioná-lo por 50 ms
      // (filtra ruído e o botão que ainda estiver preso desde a subida).
      if (!botaoSubir) {
        subirSoltoNaLiberacao = true;
        inicioPulsoSubirLiberacao = 0;
      } else if (subirSoltoNaLiberacao && !emergencia) {
        if (inicioPulsoSubirLiberacao == 0) {
          inicioPulsoSubirLiberacao = millis();
        } else if (millis() - inicioPulsoSubirLiberacao >= 50) {
          Serial.println(F("DEMANDA: liberada pelo botao SUBIR no equipamento; iniciando dosagem."));
          iniciarDosagem();
        }
      }
      break;

    case ESTADO_DOSAGEM:
#if TESTE_SEM_SENSOR_VAZAO
      // MODO TESTE: válvula totalmente aberta por tempo fixo, sem sensor de vazão.
      analogWrite(pinValvula, 255);
      if (millis() - lastSampleTime >= (unsigned long)Ti) {
        lastSampleTime = millis();
        char linhaTeste[17];
        snprintf(linhaTeste, sizeof(linhaTeste), "TESTE %lus/%lus",
                 (millis() - inicioDosagem) / 1000, TEMPO_DOSAGEM_TESTE_MS / 1000);
        imprimirLinhaLCD(1, linhaTeste);
        Serial.print(F("DOSAGEM (TESTE SEM SENSOR): "));
        Serial.print(millis() - inicioDosagem);
        Serial.println(F(" ms"));
      }
      if (millis() - inicioDosagem >= TEMPO_DOSAGEM_TESTE_MS) {
        analogWrite(pinValvula, 0);
        volumeAtual = setpointVolume; // considera o setpoint atingido
        Serial.println(F("DOSAGEM (TESTE): 3 s concluidos; setpoint considerado atingido."));
        pesagemAtiva = PESAGEM_FINAL;
        pesoFinalEnviado = false;
        pesoLeituraAtual = 0.0;
        pesoLeituraDisponivel = false;
        somaPesoPesagem = 0.0;
        leiturasPesoPesagem = 0;
        erroSemLeituraPesagemReportado = false;
        inicioPesagem = millis();
        ultimaAtualizacaoLCDPesagem = 0;
        estadoAtual = ESTADO_PESANDO;
      }
#else
      if (millis() - lastSampleTime >= (unsigned long)Ti) {
        noInterrupts();
        int pulsos = pulsovazao;
        pulsovazao = 0;
        interrupts();

        // Acumulação de volume dosado
        volumeAtual += (float)pulsos / PULSOS_POR_LITRO;
        Serial.print(F("DOSAGEM: pulsos="));
        Serial.print(pulsos);
        Serial.print(F(" | volume="));
        Serial.print(volumeAtual, 2);
        Serial.print('/');
        Serial.print(setpointVolume, 2);
        Serial.println(F(" L"));

        // Fim da Dosagem: somente quando o volume do sensor de vazão atinge o setpoint
        if (volumeAtual >= setpointVolume) {
          analogWrite(pinValvula, 0);
          Serial.print(F("DOSAGEM CONCLUIDA: volume atingido em "));
          Serial.print((millis() - inicioDosagem) / 1000.0, 1);
          Serial.print(F(" s | volume="));
          Serial.print(volumeAtual, 2);
          Serial.print('/');
          Serial.print(setpointVolume, 2);
          Serial.println(F(" L"));
          pesagemAtiva = PESAGEM_FINAL;
          pesoFinalEnviado = false;
          pesoLeituraAtual = 0.0;
          pesoLeituraDisponivel = false;
          somaPesoPesagem = 0.0;
          leiturasPesoPesagem = 0;
          erroSemLeituraPesagemReportado = false;
          inicioPesagem = millis();
          ultimaAtualizacaoLCDPesagem = 0;
          estadoAtual = ESTADO_PESANDO;
        } else {
          // CONTROLADOR PI/PID
          y = ((float)pulsos / PULSOS_POR_LITRO) *
              (60000.0 / (float)Ti);
          e = r - y;
          u = u_anterior + (2.886 * e) - (2.7964 * e_anterior);

          // Saturação
          if (u > 5.0) u = 5.0;
          if (u < 0.0) u = 0.0;

          u_anterior = u;
          e_anterior = e;

          upwm = (u * 255.0) / 5.0;
          analogWrite(pinValvula, (int)upwm);
          Serial.print(F("VAZAO: "));
          Serial.print(y, 2);
          Serial.print(F(" L/min | "));
          Serial.print(F("PWM VALVULA: "));
          Serial.println((int)upwm);

          // Atualização de Volume na IHM LCD
          char volumeTexto[8];
          char setpointTexto[8];
          char linhaLCD[17];
          dtostrf(volumeAtual, 0, 1, volumeTexto);
          dtostrf(setpointVolume, 0, 1, setpointTexto);
          snprintf(linhaLCD, sizeof(linhaLCD), "Vol:%s/%sL",
                   volumeTexto, setpointTexto);
          imprimirLinhaLCD(1, linhaLCD);
        }
        lastSampleTime = millis();
      }
#endif
      break;

    case ESTADO_FINALIZACAO:
      analogWrite(pinValvula, 0);

      if (!telemetriaFinalEnviada) {
        telemetriaFinalEnviada = true;
      }

      // Destombamento: basta o sensor CIMA (D12) acionado,
      // estável por 100 ms (filtra pulsos falsos na entrada D12).
      if (!sensorCimaAcionadoAposDosagem) {
        if (sensorBarrilCima) {
          if (inicioDestombado == 0) {
            inicioDestombado = millis();
          } else if (millis() - inicioDestombado >= 100) {
            sensorCimaAcionadoAposDosagem = true;
            avisoAguardandoSensorCima = false;
            Serial.println(F("DESTOMBADO: sensor CIMA (D12) ativo; descida liberada apos botao DESCER."));
          }
        } else {
          inicioDestombado = 0;
        }
      }

      if (sensorCimaAcionadoAposDosagem && botaoDescer && !emergencia &&
          !fimCursoInferiorAtivo) {
        avisoAguardandoSensorCima = false;
        superiorLiberadoNaDescida = false;
        inicioInferiorAtivoNaDescida = 0;
        estadoAtual = ESTADO_DESCE_BARRIL;
      }
      break;

    case ESTADO_DESCE_BARRIL: {
      // 1) FC superior precisa desacionar (barril saiu do topo).
      if (!superiorLiberadoNaDescida && !fimCursoSuperiorAtivo) {
        superiorLiberadoNaDescida = true;
        Serial.println(F("DESCIDA: fim de curso superior desacionado."));
      }

      // 2) Depois disso, FC inferior acionado e estável por 100 ms encerra o ciclo.
      bool inferiorConfirmado = false;
      if (superiorLiberadoNaDescida && fimCursoInferiorAtivo) {
        if (inicioInferiorAtivoNaDescida == 0) {
          inicioInferiorAtivoNaDescida = millis();
        } else if (millis() - inicioInferiorAtivoNaDescida >= 100) {
          inferiorConfirmado = true;
        }
      } else {
        inicioInferiorAtivoNaDescida = 0;
      }

      if (emergencia || inferiorConfirmado) {
        pararMotor();
        if (inferiorConfirmado && !emergencia) {
          Serial.println(F("DESCIDA: fim de curso inferior acionado; ciclo encerrado."));
          referenciaDemandaAtiva = false;
          dosagemLiberada = false;
          desarmeSolicitado = false;
          cicloAbortado = false;
          setpointVolume = 0.0;
          sensorCimaAcionadoAposDosagem = false;
          avisoAguardandoSensorCima = false;
          estadoAtual = ESTADO_STANDBY;
        }
      } else {
        acionarMotor(-1);
      }
      break;
    }

    case ESTADO_EMERGENCIA:
      desligarTudo();
      if (!emergencia && !paradaRemotaAtiva) {
        retornarParaStandby();
      }
      break;
  }

  // 4. ATUALIZAÇÃO DA INTERFACE VISUAL (LCD & MONITOR SERIAL)
  if (estadoAtual != estadoAnterior) {
    Serial.print(F("ESTADO: "));
    Serial.print(nomeEstado(estadoAnterior));
    Serial.print(F(" -> "));
    Serial.println(nomeEstado(estadoAtual));
    lcd.clear();

    switch (estadoAtual) {
      case ESTADO_STANDBY:
        Serial.println(F("STATUS: STANDBY"));
        imprimirLinhaLCD(0, "STANDBY");
        imprimirLinhaLCD(1, "AGUARDANDO");
        enviarStatus("STS:STANDBY");
        break;

      case ESTADO_SOBE_BARRIL:
        Serial.println(F("STATUS: SOBE BARRIL"));
        imprimirLinhaLCD(0, "SUBINDO");
        imprimirLinhaLCD(1, "MOTOR ON");
        enviarStatus("STS:SUBINDO");
        break;

      case ESTADO_TOMBAMENTO:
        Serial.println(F("STATUS: TOMBAMENTO"));
        imprimirLinhaLCD(0, "TOMBANDO");
        imprimirLinhaLCD(1, "AGUARD POSICAO");
        enviarStatus("STS:TOMBAMENTO");
        break;

      case ESTADO_PESANDO:
        Serial.println(F("STATUS: PESANDO"));
        imprimirLinhaLCD(0, "PESANDO");
        imprimirLinhaLCD(1, pesagemAtiva == PESAGEM_INICIAL ? "PESO INICIAL" : "PESO FINAL");
        enviarStatus("STS:PESANDO");
        break;

      case ESTADO_DOSAGEM:
        Serial.println(F("STATUS: DOSAGEM ATIVA"));
        imprimirLinhaLCD(0, "DOSANDO");
        enviarStatus("STS:DOSANDO");
        break;

      case ESTADO_FINALIZACAO:
        inicioDestombado = 0; // cada finalização exige um destombamento novo
        Serial.println(cicloAbortado ? F("STATUS: CANCELADO") : F("STATUS: CONCLUIDO"));
        imprimirLinhaLCD(0, cicloAbortado ? "CANCELADO" : "CONCLUIDO");
        imprimirLinhaLCD(1, "DESCER OK");
        enviarStatus("STS:FINALIZACAO");
        break;

      case ESTADO_AGUARDA_LIBERACAO: {
        subirSoltoNaLiberacao = false;  // precisa soltar e apertar SUBIR de novo
        inicioPulsoSubirLiberacao = 0;
        Serial.println(F("STATUS: AGUARDANDO LIBERACAO (botao SUBIR ou Iniciar na web)"));
        imprimirLinhaLCD(0, "SUBIR = DOSAR");
        char linhaPeso[17];
        char pesoTexto[8];
        dtostrf(pesoInicial, 0, 2, pesoTexto);
        snprintf(linhaPeso, sizeof(linhaPeso), "P:%skg DESC=X", pesoTexto);
        imprimirLinhaLCD(1, linhaPeso);
        enviarStatus("STS:AGUARDANDO");
        break;
      }

      case ESTADO_DESCE_BARRIL:
        Serial.println(F("STATUS: DESCENDO BARRIL"));
        imprimirLinhaLCD(0, "DESCENDO");
        imprimirLinhaLCD(1, "MOTOR ON");
        enviarStatus("STS:DESCENDO");
        break;

      case ESTADO_MANUAL_SUBIDA:
        Serial.println(F("STATUS: MOVIMENTO MANUAL SUBIDA"));
        imprimirLinhaLCD(0, "MANUAL");
        imprimirLinhaLCD(1, "SUBIR");
        enviarStatus("STS:SUBINDO");
        break;

      case ESTADO_MANUAL_DESCIDA:
        Serial.println(F("STATUS: MOVIMENTO MANUAL DESCIDA"));
        imprimirLinhaLCD(0, "MANUAL");
        imprimirLinhaLCD(1, "DESCER");
        enviarStatus("STS:DESCENDO");
        break;

      case ESTADO_EMERGENCIA:
        Serial.println(F("STATUS: EMERGENCIA!"));
        imprimirLinhaLCD(0, "EMERGENCIA!");
        imprimirLinhaLCD(1, "SOLTE BOTAO");
        enviarStatus("STS:EMERGENCIA");
        break;
    }
    estadoAnterior = estadoAtual;
  }

  // 5. DIAGNÓSTICO: O QUE FALTA PARA A PRÓXIMA ETAPA
  // Imprime quando alguma condição muda e relembra a cada 15 s.
  // PESANDO, DOSAGEM e manual já mostram o próprio progresso.
  {
    static uint32_t ultimoCodigoPendencias = 0xFFFFFFFFUL;
    static unsigned long ultimaPendencia = 0;

    if (estadoAtual != ESTADO_PESANDO && estadoAtual != ESTADO_DOSAGEM &&
        estadoAtual != ESTADO_MANUAL_SUBIDA && estadoAtual != ESTADO_MANUAL_DESCIDA) {
      const bool standbySemDemanda = estadoAtual == ESTADO_STANDBY && !referenciaDemandaAtiva;
      uint32_t codigo = (uint32_t)estadoAtual << 16;
      if (!standbySemDemanda) {
        codigo |= (emergencia ? 1UL : 0) | (sensorBarril ? 2UL : 0) |
                  (botaoSubir ? 4UL : 0) | (botaoDescer ? 8UL : 0) |
                  (fimCursoInferiorAtivo ? 16UL : 0) | (fimCursoSuperiorAtivo ? 32UL : 0) |
                  (sensorBarrilBaixo ? 64UL : 0) | (sensorBarrilCima ? 128UL : 0) |
                  (sensorCimaAcionadoAposDosagem ? 256UL : 0) |
                  (superiorLiberadoNaDescida ? 512UL : 0) |
                  (paradaRemotaAtiva ? 1024UL : 0) | (referenciaDemandaAtiva ? 2048UL : 0);
      }
      const bool lembrete = !standbySemDemanda && millis() - ultimaPendencia >= 15000;
      if (codigo != ultimoCodigoPendencias || lembrete) {
        ultimoCodigoPendencias = codigo;
        ultimaPendencia = millis();
        imprimirPendencias(emergencia, sensorBarril, botaoSubir, botaoDescer,
                           fimCursoInferiorAtivo, fimCursoSuperiorAtivo,
                           sensorBarrilBaixo, sensorBarrilCima, superiorLiberadoNaDescida);
      }
    } else {
      ultimoCodigoPendencias = 0xFFFFFFFFUL; // ao voltar, imprime de novo
    }
  }

  // 6. RESUMO DO REF REPETIDO (a cada 30 s, em vez de uma linha por repetição)
  if (refRepetidos > 0 && millis() - inicioJanelaRefRepetido >= 30000) {
    Serial.print(F("AVISO UART: o ESP reenviou REF "));
    Serial.print(refRepetidos);
    Serial.println(F("x em 30 s = ele NAO esta recebendo o ACK."));
    Serial.println(F("            Verifique o fio D11 (TX Arduino) -> GPIO14 do ESP e o divisor de tensao."));
    refRepetidos = 0;
  }
}