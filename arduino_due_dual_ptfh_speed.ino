/*
 * ==============================================================================
 * VELOCÍMETRO LASER DE BARREIRA DUPLA DE ALTA PRECISÃO (HARDWARE TIMING)
 * Plataforma: ARDUINO DUE (ARM Cortex-M3 @ 84 MHz - Atmel SAM3X8E)
 * Sensores: 2x Meskernel PTFH LiDAR (UART 115200 bps, ~490 Hz streaming)
 * Saída de Velocidade / Telemetria: Porta de Programação USB (Serial a 115200 bps)
 * ==============================================================================
 * 
 * MAPA DE PINOS EXATO (CONFORME SEU CIRCUITO / ESQUEMA):
 * ------------------------------------------------------------------------------
 * SENSOR 1 (Feixe 1 - Entrada / Ida):
 *   - VCC    --> 3.3V
 *   - GND    --> GND
 *   - TX     --> Arduino Due Pino 17 (RX2)
 *   - RX     --> Arduino Due Pino 16 (TX2)
 *   - PWR_EN --> Arduino Due Pino 2   (D2 - Controle de Alimentação)
 *   - Porta Serial no Due: Serial2
 * 
 * SENSOR 2 (Feixe 2 - Saída / Volta):
 *   - VCC    --> 3.3V
 *   - GND    --> GND
 *   - TX     --> Arduino Due Pino 15 (RX3)
 *   - RX     --> Arduino Due Pino 14 (TX3)
 *   - PWR_EN --> Arduino Due Pino 3   (D3 - Controle de Alimentação)
 *   - Porta Serial no Due: Serial3
 * 
 * SAÍDA DE ALARME / INDICADORES:
 *   - Pino 13 --> LED Onboard do Arduino Due (acende durante detecção de passagem)
 *   - Pino 4  --> Saída Digital de Alarme / Relé / Buzzer de excesso (3.3V)
 * 
 * COMUNICAÇÃO COM O COMPUTADOR / WEB APP:
 *   - Cabo micro-USB conectado diretamente na porta "PROGRAMMING" do Arduino Due
 *   - Taxa de comunicação: 115200 bps
 *
 * CONFIGURAÇÃO SALVA NA MEMÓRIA FLASH DO DUE (o Due não tem EEPROM):
 *   - Requer a biblioteca "DueFlashStorage" (Gerenciador de Bibliotecas da Arduino IDE).
 *   - Ficam salvos: fundo dos sensores 1 e 2, tolerâncias, Δs, filtro, limite e modo só câmera.
 *   - Ao ligar, o Due carrega a configuração; se o modo só câmera estiver salvo, já começa a
 *     marcar e envia apenas "V+XXX.0" (sem precisar do computador).
 *   - Gravar um novo programa (Upload) apaga a flash: configure e salve de novo depois.
 * ==============================================================================
 */

#include <Arduino.h>
#include <DueFlashStorage.h>

DueFlashStorage flashStore;

// Modo SÓ CÂMERA: quando true, a Porta de Programação envia APENAS "V+XXX.0"
// (todas as demais mensagens/JSON/telemetria são silenciadas). Comandos: c = liga, c0 = desliga
bool cameraOnly = false;

class NullPrint : public Print {
 public:
  size_t write(uint8_t) { return 1; }
  size_t write(const uint8_t *, size_t n) { return n; }
};
NullPrint nullOut;

// Fila de saída sem bloqueio: o buffer de transmissão da serial do Due tem só 128 bytes e, cheio,
// o print trava o loop por vários milissegundos. Isso atrasava a leitura do segundo feixe e
// distorcia o tempo medido. Os textos vão para esta fila e saem aos poucos (txq.pump()).
class TxQueue : public Print {
 public:
  static const uint16_t N = 2048;
  uint8_t buf[N];
  uint16_t head = 0, tail = 0;
  size_t write(uint8_t c) {
    uint16_t n = (uint16_t)((head + 1) % N);
    if (n == tail) return 0;          // fila cheia: descarta em vez de travar a medição
    buf[head] = c; head = n; return 1;
  }
  void pump() {
    int room = Serial.availableForWrite();
    while (room-- > 0 && tail != head) { Serial.write(buf[tail]); tail = (uint16_t)((tail + 1) % N); }
  }
  void drain() { while (tail != head) pump(); Serial.flush(); }
};
TxQueue txq;
#define OUT (*(cameraOnly ? (Print*)&nullOut : (Print*)&txq))


// Definição de Pinos conforme seu circuito
const int PIN_PWR_EN_1   = 2;  // Pino D2: Habilita alimentação do Sensor 1
const int PIN_PWR_EN_2   = 3;  // Pino D3: Habilita alimentação do Sensor 2
const int PIN_ALARM      = 4;  // Pino D4: Saída opcional de alarme de excesso
const int PIN_LED_ONBOARD = 13; // LED nativo da placa Due

// --- PARÂMETROS CONFIGURÁVEIS DA ARMADILHA ÓPTICA ---
float trapDistanceMeters = 0.50f;     // Distância física entre Feixe A e Feixe B (sem limite mínimo)
float maxSpeedLimitKmH = 60.0f;       // Limite para acionar o alarme de excesso (km/h)
float bgDistA = 4.00f;                // Distância da parede de fundo do Sensor 1 (metros)
float tolA = 0.50f;                   // Tolerância de corte do Sensor 1
float bgDistB = 4.00f;                // Distância da parede de fundo do Sensor 2 (metros)
float tolB = 0.50f;                   // Tolerância de corte do Sensor 2
uint16_t cameraDelayMs = 900;         // Atraso para enviar V+XXX.0 à câmera depois da passagem (ms)
uint8_t filterSamplesRequired = 3;    // Amostras consecutivas para confirmação anti-ruído (~6ms)
const unsigned long timeoutMicros = 5000000UL; // 5 segundos de timeout para passagem incompleta

// --- CONFIGURAÇÃO PERSISTENTE (FLASH) ---
const uint32_t CFG_MAGIC_V1 = 0x4C415331UL;  // "LAS1" (sem atraso da câmera)
const uint32_t CFG_MAGIC = 0x4C415332UL;     // "LAS2"
const uint32_t CFG_ADDR  = 0;             // endereço dentro da área reservada da DueFlashStorage

struct SavedConfig {
  uint32_t magic;
  float trapDistanceMeters;
  float maxSpeedLimitKmH;
  float bgDistA;
  float tolA;
  float bgDistB;
  float tolB;
  uint8_t filterSamplesRequired;
  uint8_t cameraOnly;
  uint16_t cameraDelayMs;   // atraso do envio V+XXX.0 para a câmera (ms); era "reserved" na versão LAS1
  uint32_t checksum;
};

uint32_t configChecksum(const SavedConfig &c) {
  const uint8_t *p = (const uint8_t *)&c;
  uint32_t sum = 0x1234ABCDUL;
  for (size_t i = 0; i < offsetof(SavedConfig, checksum); i++) sum = (sum * 31UL) + p[i];
  return sum;
}

bool loadConfig() {
  SavedConfig c;
  memcpy(&c, flashStore.readAddress(CFG_ADDR), sizeof(c));
  if ((c.magic != CFG_MAGIC && c.magic != CFG_MAGIC_V1) || c.checksum != configChecksum(c)) return false;
  // Configuração salva antes do atraso existir: mantém o padrão do atraso.
  if (c.magic == CFG_MAGIC && c.cameraDelayMs <= 10000) cameraDelayMs = c.cameraDelayMs;
  trapDistanceMeters = c.trapDistanceMeters;
  maxSpeedLimitKmH = c.maxSpeedLimitKmH;
  bgDistA = c.bgDistA;
  tolA = c.tolA;
  bgDistB = c.bgDistB;
  tolB = c.tolB;
  filterSamplesRequired = c.filterSamplesRequired;
  cameraOnly = c.cameraOnly != 0;
  return true;
}

bool saveConfig() {
  SavedConfig c;
  memset(&c, 0, sizeof(c));
  c.magic = CFG_MAGIC;
  c.trapDistanceMeters = trapDistanceMeters;
  c.maxSpeedLimitKmH = maxSpeedLimitKmH;
  c.bgDistA = bgDistA;
  c.tolA = tolA;
  c.bgDistB = bgDistB;
  c.tolB = tolB;
  c.filterSamplesRequired = filterSamplesRequired;
  c.cameraOnly = cameraOnly ? 1 : 0;
  c.cameraDelayMs = cameraDelayMs;
  c.checksum = configChecksum(c);
  return flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
}

void eraseConfig() {
  SavedConfig c;
  memset(&c, 0xFF, sizeof(c));
  flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
}

// Relatório completo da configuração (JSON) para o index.html preencher os campos.
void printConfigJson(Print &out, bool saved) {
  out.print(F("{\"type\":\"CONFIG_ALL\",\"trapDist\":")); out.print(trapDistanceMeters, 3);
  out.print(F(",\"maxSpeed\":")); out.print(maxSpeedLimitKmH, 1);
  out.print(F(",\"bgA\":")); out.print(bgDistA, 3);
  out.print(F(",\"tolA\":")); out.print(tolA, 2);
  out.print(F(",\"bgB\":")); out.print(bgDistB, 3);
  out.print(F(",\"tolB\":")); out.print(tolB, 2);
  out.print(F(",\"filterSamples\":")); out.print(filterSamplesRequired);
  out.print(F(",\"cameraOnly\":")); out.print(cameraOnly ? F("true") : F("false"));
  out.print(F(",\"cameraDelayMs\":")); out.print(cameraDelayMs);
  out.print(F(",\"saved\":")); out.print(saved ? F("true") : F("false"));
  out.println(F("}"));
}

bool configLoadedFromFlash = false;

// Buffers de Recepção dos Sensores
#define BUF_SIZE 64
uint8_t bufA[BUF_SIZE], bufB[BUF_SIZE];
uint8_t idxA = 0, idxB = 0;

// Estado Atual dos Sensores
float currentDistA = 0.0f;
float currentDistB = 0.0f;
bool currentValidA = false;
bool currentValidB = false;
unsigned long packetCountA = 0;
unsigned long packetCountB = 0;
float rateA_Hz = 0.0f;
float rateB_Hz = 0.0f;

// Máquina de Estados do Velocímetro de Barreira Dupla
// REARM: depois de uma passagem (ou timeout), só volta a medir quando os DOIS feixes ficam livres.
enum TrapState { IDLE, WAITING_B, WAITING_A, REARM };
unsigned long bothClearSinceMicros = 0;
const unsigned long REARM_CLEAR_MICROS = 150000UL; // 150 ms com os dois feixes livres
TrapState trapState = IDLE;

unsigned long triggerMicrosA = 0;
unsigned long triggerMicrosB = 0;
unsigned long clearMicrosA = 0;
unsigned long clearMicrosB = 0;
unsigned long pendingMicrosA = 0;
unsigned long pendingMicrosB = 0;
uint8_t countBlockedA = 0;
uint8_t countBlockedB = 0;
bool isBlockedA = false;
bool isBlockedB = false;

unsigned long lastPassMicros = 0;
unsigned long passCounter = 0;

// Timers de Telemetria Periódica para o Web App
unsigned long lastTelemetryMillis = 0;
unsigned long lastRateCalcMillis = 0;

// Comandos do Protocolo Meskernel PTFH
const uint8_t CMD_CONTINUOUS[] = { 0xFA, 0x01, 0xFF, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0xFF };
const uint8_t CMD_FREQ_100HZ[] = { 0xFA, 0x04, 0x0A, 0x64, 0x94 };

// CRC padrão Meskernel (Soma de bytes módulo 256)
uint8_t calcCRC(const uint8_t *data, uint8_t len) {
  uint16_t sum = 0;
  for (uint8_t i = 0; i < len; i++) sum += data[i];
  return (uint8_t)(sum & 0xFF);
}

// Envia comandos de inicialização para os sensores
void wakeSensors() {
  OUT.println(F("[DUE] Habilitando alimentação dos Sensores 1 e 2 (D2/D3 = HIGH)..."));
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);
  delay(120); // Aguarda inicialização do circuito interno do sensor

  OUT.println(F("[DUE] Enviando comandos de ativação (Sensor 1 em Serial2 / Sensor 2 em Serial3)..."));
  
  // Laser ON (ASCII 'O')
  Serial2.print("O\r\n");
  Serial3.print("O\r\n");
  delay(60);

  // Frequência rápida (100 Hz / ~490 Hz streaming)
  Serial2.write(CMD_FREQ_100HZ, sizeof(CMD_FREQ_100HZ));
  Serial3.write(CMD_FREQ_100HZ, sizeof(CMD_FREQ_100HZ));
  delay(60);

  // Modo contínuo binário
  Serial2.write(CMD_CONTINUOUS, sizeof(CMD_CONTINUOUS));
  Serial3.write(CMD_CONTINUOUS, sizeof(CMD_CONTINUOUS));
  delay(60);

  // Comando C (Contínuo)
  Serial2.print("C\r\n");
  Serial3.print("C\r\n");
  
  OUT.println(F("[DUE] Sensores ativados no modo contínuo de alta taxa!"));
  OUT.println(F("{\"type\":\"ACK\",\"msg\":\"Sensores ativados com sucesso!\"}"));
}

// Power Cycle (desliga e liga os pinos PWR_EN para reset físico dos sensores)
void powerCycleSensors() {
  OUT.println(F("[DUE] Executando Power Cycle nos sensores (D2/D3 -> LOW -> HIGH)..."));
  digitalWrite(PIN_PWR_EN_1, LOW);
  digitalWrite(PIN_PWR_EN_2, LOW);
  delay(350);
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);
  delay(200);
  wakeSensors();
}

// Modo debug: quando true, prefixa a mensagem da câmera com "CAMERA -> "
bool debug = false;

// Envios agendados para a câmera: a velocidade sai cameraDelayMs depois da passagem, sem travar o
// loop (com delay() o Arduino pararia de ler os sensores e perderia o carro seguinte).
struct PendingCameraSend { bool used; unsigned long dueMillis; int velocidade; };
PendingCameraSend pendingSends[6];

void enviaVelocidade(int velocidade);

// passMillis: instante da passagem (corte do 2º feixe). A foto sai cameraDelayMs depois dele; se a
// conferência da passagem terminar depois disso, sai na hora.
void agendaVelocidade(int velocidade, unsigned long passMillis) {
  unsigned long due = passMillis + cameraDelayMs;
  if (cameraDelayMs == 0 || (long)(millis() - due) >= 0) { enviaVelocidade(velocidade); return; }
  for (auto &p : pendingSends) {
    if (!p.used) { p.used = true; p.dueMillis = due; p.velocidade = velocidade; return; }
  }
  enviaVelocidade(velocidade);  // fila cheia (muitas passagens seguidas): envia na hora
}

void processaEnviosAgendados() {
  unsigned long now = millis();
  for (auto &p : pendingSends) {
    if (p.used && (long)(now - p.dueMillis) >= 0) { p.used = false; enviaVelocidade(p.velocidade); }
  }
}

// Envia a velocidade pela Porta de Programação no formato "V+075.0\r\n"
void enviaVelocidade(int velocidade) {
  char mensagem[12];
  sprintf(mensagem, "V+%03d.0\r\n", velocidade);

  Print &dst = cameraOnly ? (Print &)Serial : (Print &)txq;
  if (debug) {
    dst.print("CAMERA -> ");
  }
  dst.print(mensagem);
}

// Finaliza o cálculo de velocidade quando o segundo feixe é acionado
void finalizeSpeed(unsigned long deltaMicros, const char *dirCode, const char *dirDescription, unsigned long passMillis) {
  float deltaSec = (float)deltaMicros / 1000000.0f;
  if (deltaSec <= 0.000001f) return;

  float speed_m_s = trapDistanceMeters / deltaSec;
  float speed_km_h = speed_m_s * 3.6f;
  float deltaMs = (float)deltaMicros / 1000.0f;

  passCounter++;
  lastPassMicros = micros();
  bool overspeed = (speed_km_h > maxSpeedLimitKmH);

  // Duração de oclusão de feixe (estimativa de comprimento do veículo)
  unsigned long cutMicrosA = (clearMicrosA > triggerMicrosA) ? (clearMicrosA - triggerMicrosA) : 0;
  unsigned long cutMicrosB = (clearMicrosB > triggerMicrosB) ? (clearMicrosB - triggerMicrosB) : 0;
  float cutDurationSec = 0.0f;
  if (cutMicrosA > 0 && cutMicrosB > 0) cutDurationSec = ((float)cutMicrosA + (float)cutMicrosB) / 2000000.0f;
  else if (cutMicrosA > 0) cutDurationSec = (float)cutMicrosA / 1000000.0f;
  else if (cutMicrosB > 0) cutDurationSec = (float)cutMicrosB / 1000000.0f;
  float estLengthM = speed_m_s * cutDurationSec;

  // Acionamento de alarme físico
  if (overspeed) {
    digitalWrite(PIN_ALARM, HIGH);
    digitalWrite(PIN_LED_ONBOARD, HIGH);
  }

  // 1. Saída Formatada Amigável (Visualização em qualquer Monitor Serial)
  OUT.println();
  OUT.println(F("=================================================="));
  OUT.print(F("⚡ PASSAGEM #")); OUT.print(passCounter);
  OUT.println(F(" DETECTADA (ARDUINO DUE - HARDWARE TIMING)!"));
  OUT.print(F("   Sentido: ")); OUT.println(dirDescription);
  OUT.print(F("   Distância entre sensores (Δs): ")); OUT.print(trapDistanceMeters, 3); OUT.println(F(" m"));
  OUT.print(F("   Tempo de Trânsito (Δt): ")); OUT.print(deltaMs, 3);
  OUT.print(F(" ms (")); OUT.print(deltaMicros); OUT.println(F(" µs)"));
  OUT.print(F("   VELOCIDADE: ")); OUT.print(speed_km_h, 2); OUT.print(F(" km/h  ("));
  OUT.print(speed_m_s, 2); OUT.println(F(" m/s)"));
  if (estLengthM > 0.05f) {
    OUT.print(F("   Comprimento Estimado: ")); OUT.print(estLengthM, 2); OUT.println(F(" m"));
  }
  if (overspeed) {
    OUT.println(F("   ⚠ ALERTA: VELOCIDADE ACIMA DO LIMITE CONFIGURADO!"));
  } else {
    OUT.println(F("   ✓ Velocidade regular."));
  }
  OUT.println(F("=================================================="));

  // 2. Saída em JSON para o Web App (lido diretamente pela interface)
  OUT.print(F("{\"type\":\"PASS\",\"id\":"));
  OUT.print(passCounter);
  OUT.print(F(",\"kmh\":"));
  OUT.print(speed_km_h, 2);
  OUT.print(F(",\"ms\":"));
  OUT.print(speed_m_s, 2);
  OUT.print(F(",\"deltaMs\":"));
  OUT.print(deltaMs, 3);
  OUT.print(F(",\"deltaUs\":"));
  OUT.print(deltaMicros);
  OUT.print(F(",\"trapDist\":"));
  OUT.print(trapDistanceMeters, 3);
  OUT.print(F(",\"dir\":\""));
  OUT.print(dirCode);
  OUT.print(F("\",\"overspeed\":"));
  OUT.print(overspeed ? F("true") : F("false"));
  OUT.print(F(",\"cutMsA\":"));
  OUT.print((float)cutMicrosA / 1000.0f, 1);
  OUT.print(F(",\"cutMsB\":"));
  OUT.print((float)cutMicrosB / 1000.0f, 1);
  OUT.print(F(",\"estLengthM\":"));
  OUT.print(estLengthM, 2);
  OUT.println(F("}"));

  // 3. Saída da velocidade no formato da câmera (V+XXX.0) na porta de programação
  int velocidadeInt = (int)(speed_km_h + 0.5f);
  if (velocidadeInt > 999) velocidadeInt = 999;
  agendaVelocidade(velocidadeInt, passMillis);

  if (overspeed) {
    delay(120);
    digitalWrite(PIN_ALARM, LOW);
    digitalWrite(PIN_LED_ONBOARD, LOW);
  }
}

// --- CONFERÊNCIA DA PASSAGEM (contra leituras falsas) ---
// A velocidade medida pela frente do carro só é aceita depois que os dois feixes liberam e a
// velocidade medida pela traseira (tempo entre as liberações) confere. Picos de leitura falsa num
// dos feixes davam passagens de ~100 km/h que não existiam.
const float VERIFY_MAX_DIFF = 0.35f;              // diferença máxima frente x traseira (35%)
const unsigned long VERIFY_TIMEOUT_MS = 3000UL;   // carro parado no feixe: aceita só pela frente
struct PassCandidate {
  bool pending;
  char first;                 // 'A' ou 'B': feixe cortado primeiro
  unsigned long deltaMicros;  // tempo entre os cortes (frente do carro)
  unsigned long passMillis;   // instante do corte do 2º feixe
};
PassCandidate cand = { false, 'A', 0, 0 };

void rejectPass(const __FlashStringHelper *reason, unsigned long deltaMicros) {
  OUT.print(F("{\"type\":\"REJECT\",\"reason\":\"")); OUT.print(reason);
  OUT.print(F("\",\"deltaUs\":")); OUT.print(deltaMicros);
  OUT.print(F(",\"kmh\":")); OUT.print(deltaMicros ? trapDistanceMeters / ((float)deltaMicros / 1000000.0f) * 3.6f : 0.0f, 1);
  OUT.println(F("}"));
  OUT.print(F("[DUE] ✗ Passagem descartada: ")); OUT.println(reason);
}

void acceptCandidate() {
  cand.pending = false;
  if (cand.first == 'A') finalizeSpeed(cand.deltaMicros, "A->B", "Sensor 1 ➔ Sensor 2 (Ida)", cand.passMillis);
  else finalizeSpeed(cand.deltaMicros, "B->A", "Sensor 2 ➔ Sensor 1 (Volta)", cand.passMillis);
}

// Chamado no loop: decide o candidato quando os dois feixes liberarem (ou no tempo limite).
void verifyCandidate() {
  if (!cand.pending) return;
  if (!isBlockedA && !isBlockedB) {
    unsigned long clearFirst = (cand.first == 'A') ? clearMicrosA : clearMicrosB;
    unsigned long clearSecond = (cand.first == 'A') ? clearMicrosB : clearMicrosA;
    long rearDelta = (long)(clearSecond - clearFirst);
    if (rearDelta <= 400) {
      cand.pending = false;
      rejectPass(F("traseira saiu na ordem errada (leitura falsa)"), cand.deltaMicros);
      return;
    }
    float front = (float)cand.deltaMicros, rear = (float)rearDelta;
    float diff = fabsf(front - rear) / ((front > rear) ? front : rear);
    if (diff > VERIFY_MAX_DIFF) {
      cand.pending = false;
      rejectPass(F("frente e traseira não conferem (leitura falsa)"), cand.deltaMicros);
      return;
    }
    acceptCandidate();
  } else if (millis() - cand.passMillis > VERIFY_TIMEOUT_MS) {
    acceptCandidate();  // carro parado/lento sob o feixe: fica a medida da frente
  }
}

// Disparo instantâneo do feixe (borda livre -> cortado, com o horário do 1º pacote do corte)
void onSensorTriggered(char sensor, unsigned long instantMicros) {
  digitalWrite(PIN_LED_ONBOARD, HIGH);

  if (trapState == IDLE) {
    // Só começa se o outro feixe estiver livre: os dois cortados ao mesmo tempo não dizem o sentido.
    bool otherBlocked = (sensor == 'A') ? isBlockedB : isBlockedA;
    if (otherBlocked) return;
    if (sensor == 'A') {
      trapState = WAITING_B;
      triggerMicrosA = instantMicros;
    } else {
      trapState = WAITING_A;
      triggerMicrosB = instantMicros;
    }
    // Aviso curto pela fila (não trava): nada pode atrasar a leitura do segundo feixe.
    OUT.println(sensor == 'A' ? F("{\"type\":\"TRIGGER\",\"sensor\":\"A\"}") : F("{\"type\":\"TRIGGER\",\"sensor\":\"B\"}"));
  } else if ((trapState == WAITING_B && sensor == 'B') || (trapState == WAITING_A && sensor == 'A')) {
    char first = (trapState == WAITING_B) ? 'A' : 'B';
    unsigned long deltaMicros = instantMicros - ((first == 'A') ? triggerMicrosA : triggerMicrosB);
    bool firstStillBlocked = (first == 'A') ? isBlockedA : isBlockedB;
    trapState = REARM;
    bothClearSinceMicros = 0;
    if (deltaMicros <= 400 || deltaMicros > timeoutMicros) return;
    // Um carro é bem maior que a distância entre os feixes: o 1º feixe tem que continuar cortado.
    if (!firstStillBlocked) {
      rejectPass(F("o 1º feixe já tinha liberado (leitura falsa)"), deltaMicros);
      return;
    }
    cand.pending = true;
    cand.first = first;
    cand.deltaMicros = deltaMicros;
    cand.passMillis = millis();
  }
  // Demais casos (feixe que já começou cortando de novo, REARM...) são ignorados.
}

void onSensorCleared(char sensor, unsigned long instantMicros) {
  if (sensor == 'A') clearMicrosA = instantMicros;
  else clearMicrosB = instantMicros;

  if (!isBlockedA && !isBlockedB) {
    digitalWrite(PIN_LED_ONBOARD, LOW);
  }
}

// Parser de stream binário dos sensores LiDAR (um byte por chamada; o loop lê os dois sensores
// intercalados, senão os pacotes do Sensor 2 esperavam o Sensor 1 esvaziar e ganhavam horário atrasado)
void parseSensorByte(uint8_t b, uint8_t *buf, uint8_t &idx, char sensorName) {
  {
    if (idx < BUF_SIZE) buf[idx++] = b;
    else {
      memmove(buf, buf + 1, BUF_SIZE - 1);
      buf[BUF_SIZE - 1] = b;
    }

    while (idx >= 2) {
      if (buf[0] == 0xFB && buf[1] == 0x03) {
        if (idx < 4) break;
        uint8_t payloadLen = buf[3];
        uint8_t totalLen = 4 + payloadLen + 1;
        if (idx < totalLen) break;

        if (calcCRC(buf, totalLen - 1) == buf[totalLen - 1]) {
          bool isValid = ((buf[4] | (buf[5] << 8)) == 1);
          uint16_t rawDist = buf[6] | (buf[7] << 8);
          float distM = (float)rawDist / 10.0f; // decímetros para metros

          if (sensorName == 'A') {
            currentDistA = distM;
            currentValidA = isValid;
            packetCountA++;
          } else {
            currentDistB = distM;
            currentValidB = isValid;
            packetCountB++;
          }

          float bg = (sensorName == 'A') ? bgDistA : bgDistB;
          float tol = (sensorName == 'A') ? tolA : tolB;
          float cutoff = bg - tol;

          // DISPARO INSTANTÂNEO COM FILTRO ANTI-RUÍDO:
          // 1. Objeto passou em frente da parede de fundo (distM < cutoff)
          // 2. OU feixe interrompido / perdeu eco da parede (!isValid ou <= 0.04m)
          bool hasBgCalibrated = (bg > 0.30f);
          bool isDistanceTrigger = (isValid && distM < cutoff && distM > 0.04f);
          bool isBeamInterrupted = (hasBgCalibrated && (!isValid || distM <= 0.04f));
          bool blocked = isDistanceTrigger || isBeamInterrupted;

          bool &isBlocked = (sensorName == 'A') ? isBlockedA : isBlockedB;
          uint8_t &countBlocked = (sensorName == 'A') ? countBlockedA : countBlockedB;
          unsigned long &pendingMicros = (sensorName == 'A') ? pendingMicrosA : pendingMicrosB;

          if (blocked) {
            // Guarda o timestamp exato do 1º pacote do corte
            if (countBlocked == 0) pendingMicros = micros();
            if (countBlocked < 255) countBlocked++;

            if (countBlocked >= filterSamplesRequired && !isBlocked) {
              isBlocked = true;
              onSensorTriggered(sensorName, pendingMicros);
            }
          } else {
            countBlocked = 0;
            if (isBlocked && isValid && distM >= cutoff) {
              isBlocked = false;
              onSensorCleared(sensorName, micros());
            }
          }
        }
        uint8_t rem = idx - totalLen;
        memmove(buf, buf + totalLen, rem);
        idx = rem;
      } else {
        memmove(buf, buf + 1, idx - 1);
        idx--;
      }
    }
  }
}

// Processamento de comandos vindos do Computador / Web App pela Porta de Programação
void processSerialCommands() {
  while (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() == 0) continue;

    // Ajuste de Distância entre Sensores (ex: d0.50 ou d1.25)
    if (cmd.startsWith("d") || cmd.startsWith("D")) {
      float newD = cmd.substring(1).toFloat();
      if (newD > 0.0005f) {
        trapDistanceMeters = newD;
        OUT.print(F("[DUE] Distância entre sensores (Δs) ajustada para: "));
        OUT.print(trapDistanceMeters, 3);
        OUT.println(F(" m"));
        OUT.print(F("{\"type\":\"CONFIG\",\"trapDist\":"));
        OUT.print(trapDistanceMeters, 3);
        OUT.println(F("}"));
      }
    }
    // Captura dos Fundos Atuais (Comando 'b')
    else if (cmd.equalsIgnoreCase("b")) {
      if (currentDistA > 0.1f) bgDistA = currentDistA;
      if (currentDistB > 0.1f) bgDistB = currentDistB;
      OUT.print(F("[DUE] 🎯 Novos Fundos Capturados: Sensor 1 = "));
      OUT.print(bgDistA, 2);
      OUT.print(F("m (Corte: < "));
      OUT.print(bgDistA - tolA, 2);
      OUT.print(F("m) | Sensor 2 = "));
      OUT.print(bgDistB, 2);
      OUT.print(F("m (Corte: < "));
      OUT.print(bgDistB - tolB, 2);
      OUT.println(F("m)"));
      OUT.print(F("{\"type\":\"BG_UPDATE\",\"bgA\":"));
      OUT.print(bgDistA, 2);
      OUT.print(F(",\"tolA\":"));
      OUT.print(tolA, 2);
      OUT.print(F(",\"bgB\":"));
      OUT.print(bgDistB, 2);
      OUT.print(F(",\"tolB\":"));
      OUT.print(tolB, 2);
      OUT.println(F("}"));
    }
    // Ajuste de Tolerância (ex: t0.50 ou t0.30)
    else if (cmd.startsWith("t") || cmd.startsWith("T")) {
      float newTol = cmd.substring(1).toFloat();
      if (newTol >= 0.05f && newTol <= 5.0f) {
        tolA = newTol;
        tolB = newTol;
        OUT.print(F("[DUE] Tolerância ajustada para: "));
        OUT.print(newTol, 2);
        OUT.println(F(" m"));
        OUT.print(F("{\"type\":\"CONFIG\",\"tol\":"));
        OUT.print(newTol, 2);
        OUT.println(F("}"));
      }
    }
    // Ajuste do Filtro de Amostras (ex: f2 ou f3)
    else if (cmd.startsWith("f") || cmd.startsWith("F")) {
      int newF = cmd.substring(1).toInt();
      if (newF >= 1 && newF <= 10) {
        filterSamplesRequired = (uint8_t)newF;
        OUT.print(F("[DUE] Filtro anti-ruído ajustado para: "));
        OUT.print(filterSamplesRequired);
        OUT.println(F(" amostras consecutivas."));
        OUT.print(F("{\"type\":\"CONFIG\",\"filterSamples\":"));
        OUT.print(filterSamplesRequired);
        OUT.println(F("}"));
      }
    }
    // Acordar Sensores (Comando 'w')
    else if (cmd.equalsIgnoreCase("w")) {
      wakeSensors();
    }
    // Power Cycle / Reiniciar alimentação (Comando 'p')
    else if (cmd.equalsIgnoreCase("p")) {
      powerCycleSensors();
    }
    // Zerar Contador de Passagens (Comando 'z')
    else if (cmd.equalsIgnoreCase("z")) {
      passCounter = 0;
      OUT.println(F("[DUE] Contador de passagens zerado."));
      OUT.println(F("{\"type\":\"CONFIG\",\"passCounter\":0}"));
    }
    // Salvar e iniciar o modo só câmera (cs): grava tudo na flash com o modo câmera ligado.
    // A partir daqui o Due só envia "V+XXX.0" e, ao ser religado, já começa direto nesse modo.
    else if (cmd.equalsIgnoreCase("cs")) {
      bool prev = cameraOnly;
      cameraOnly = true;          // grava já com o modo câmera ligado
      bool ok = saveConfig();
      cameraOnly = prev;          // a confirmação ainda sai com o modo anterior
      if (ok) configLoadedFromFlash = true;
      OUT.print(F("{\"type\":\"SAVED\",\"cameraOnly\":true,\"ok\":"));
      OUT.print(ok ? F("true") : F("false")); OUT.println(F("}"));
      OUT.println(ok ? F("[DUE] 💾 Configuração salva. Modo só câmera LIGADO: já está marcando (envia apenas V+XXX.0).")
                     : F("[DUE] ERRO ao gravar a flash. Modo só câmera ligado só até desligar."));
      txq.drain();
      cameraOnly = true;
    }
    // Modo só câmera temporário (c = liga, c0 = desliga até o próximo religamento)
    else if (cmd.equalsIgnoreCase("c") || cmd.equalsIgnoreCase("c1")) {
      cameraOnly = true;
    }
    else if (cmd.equalsIgnoreCase("c0")) {
      cameraOnly = false;
      OUT.println(F("[DUE] Modo só câmera DESLIGADO (temporário: para ficar assim ao religar, envie 's')."));
      printConfigJson(OUT, configLoadedFromFlash);
    }
    // Salvar a configuração atual na flash (s)
    else if (cmd.equalsIgnoreCase("s")) {
      bool ok = saveConfig();
      if (ok) configLoadedFromFlash = true;
      OUT.println(ok ? F("[DUE] 💾 Configuração salva na memória do Arduino.") : F("[DUE] ERRO ao gravar a flash."));
      OUT.print(F("{\"type\":\"SAVED\",\"cameraOnly\":")); OUT.print(cameraOnly ? F("true") : F("false"));
      OUT.print(F(",\"ok\":")); OUT.print(ok ? F("true") : F("false")); OUT.println(F("}"));
    }
    // Ler a configuração atual (k)
    else if (cmd.equalsIgnoreCase("k")) {
      printConfigJson(OUT, configLoadedFromFlash);
    }
    // Apagar a configuração salva (x): volta aos valores padrão no próximo religamento
    else if (cmd.equalsIgnoreCase("x")) {
      eraseConfig();
      configLoadedFromFlash = false;
      OUT.println(F("[DUE] Configuração salva apagada. Valores padrão no próximo religamento."));
    }
    // Distância de fundo digitada (ga<m> = Sensor 1, gb<m> = Sensor 2, g<m> = os dois)
    else if (cmd.startsWith("ga") || cmd.startsWith("GA") || cmd.startsWith("gb") || cmd.startsWith("GB") || cmd.startsWith("g") || cmd.startsWith("G")) {
      char which = (cmd.length() > 1) ? (char)tolower(cmd.charAt(1)) : ' ';
      bool single = (which == 'a' || which == 'b');
      float v = cmd.substring(single ? 2 : 1).toFloat();
      if (v > 0.1f && v < 100.0f) {
        if (!single || which == 'a') bgDistA = v;
        if (!single || which == 'b') bgDistB = v;
        OUT.print(F("[DUE] Fundo ajustado: Sensor 1 = ")); OUT.print(bgDistA, 3);
        OUT.print(F(" m | Sensor 2 = ")); OUT.print(bgDistB, 3); OUT.println(F(" m"));
        OUT.print(F("{\"type\":\"BG_UPDATE\",\"bgA\":")); OUT.print(bgDistA, 2);
        OUT.print(F(",\"tolA\":")); OUT.print(tolA, 2);
        OUT.print(F(",\"bgB\":")); OUT.print(bgDistB, 2);
        OUT.print(F(",\"tolB\":")); OUT.print(tolB, 2); OUT.println(F("}"));
      }
    }
    // Atraso do envio para a câmera (y<ms>, ex: y900; y0 = envia na hora)
    else if (cmd.startsWith("y") || cmd.startsWith("Y")) {
      long v = cmd.substring(1).toInt();
      if (v >= 0 && v <= 10000) {
        cameraDelayMs = (uint16_t)v;
        OUT.print(F("[DUE] Atraso para a câmera: ")); OUT.print(cameraDelayMs); OUT.println(F(" ms"));
        OUT.print(F("{\"type\":\"CONFIG\",\"cameraDelayMs\":")); OUT.print(cameraDelayMs); OUT.println(F("}"));
      }
    }
    // Limite de velocidade para o alarme (l<km/h>)
    else if (cmd.startsWith("l") || cmd.startsWith("L")) {
      float v = cmd.substring(1).toFloat();
      if (v > 0.0f && v < 1000.0f) {
        maxSpeedLimitKmH = v;
        OUT.print(F("{\"type\":\"CONFIG\",\"maxSpeed\":")); OUT.print(maxSpeedLimitKmH, 1); OUT.println(F("}"));
      }
    }
    // Ajuda (Comando '?')
    else if (cmd.equals("?") || cmd.equalsIgnoreCase("help")) {
      OUT.println(F("\n--- COMANDOS DISPONÍVEIS NO ARDUINO DUE ---"));
      OUT.println(F("  b        -> Captura distâncias atuais como parede de fundo Sensor 1 e 2"));
      OUT.println(F("  d<valor> -> Ajusta distância física entre sensores (ex: d0.50)"));
      OUT.println(F("  t<valor> -> Ajusta tolerância do feixe em metros (ex: t0.50)"));
      OUT.println(F("  f<n>     -> Ajusta filtro anti-ruído em amostras (ex: f3)"));
      OUT.println(F("  w        -> Acorda e reinicializa os sensores LiDAR"));
      OUT.println(F("  p        -> Reinicia alimentação dos sensores via D2/D3 (Power Cycle)"));
      OUT.println(F("  z        -> Zera o contador de passagens"));
      OUT.println(F("  ga<m> / gb<m> / g<m> -> Fundo do Sensor 1 / 2 / ambos (ex: ga4.20)"));
      OUT.println(F("  l<km/h>  -> Limite do alarme (ex: l60)"));
      OUT.println(F("  y<ms>    -> Atraso do envio V+XXX.0 para a câmera (ex: y900; y0 = na hora)"));
      OUT.println(F("  s        -> Salva a configuração na memória do Arduino"));
      OUT.println(F("  cs       -> Salva e liga o modo só câmera (já começa assim ao religar)"));
      OUT.println(F("  c / c0   -> Liga / desliga o modo só câmera até o próximo religamento"));
      OUT.println(F("  k        -> Mostra a configuração atual (JSON)"));
      OUT.println(F("  x        -> Apaga a configuração salva"));
      OUT.println(F("-------------------------------------------\n"));
    }
  }
}

void setup() {
  // Inicializa a Porta de Programação do Arduino Due (Pinos 0 e 1 via ATmega16U2)
  Serial.begin(115200);

  // Carrega a configuração salva (fundo, Δs, tolerância, filtro, modo só câmera)
  configLoadedFromFlash = loadConfig();

  // 1. Configura os pinos de alimentação D2 (Sensor 1) e D3 (Sensor 2)
  pinMode(PIN_PWR_EN_1, OUTPUT);
  pinMode(PIN_PWR_EN_2, OUTPUT);
  
  // Habilita a alimentação (PWR_EN = HIGH)
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);

  // Pinos de Alarme e LED Onboard
  pinMode(PIN_ALARM, OUTPUT);
  pinMode(PIN_LED_ONBOARD, OUTPUT);
  digitalWrite(PIN_ALARM, LOW);
  digitalWrite(PIN_LED_ONBOARD, LOW);

  // Aguarda estabilização da conexão serial e inicialização do circuito
  delay(1200);

  OUT.println(F("\n========================================================"));
  OUT.println(F("   VELOCÍMETRO LASER DUPLO MESKERNEL PTFH - ARDUINO DUE  "));
  OUT.println(F("          Hardware Timing @ 84 MHz (Microsegundos)       "));
  OUT.println(F("========================================================"));
  OUT.println(F("Pinagem Ativa:"));
  OUT.println(F("  Sensor 1 -> Serial2 (RX2=17, TX2=16) | PWR_EN: Pino D2"));
  OUT.println(F("  Sensor 2 -> Serial3 (RX3=15, TX3=14) | PWR_EN: Pino D3"));
  OUT.println(F("  Saída Velocidade: Porta de Programação USB (115200 bps)"));
  OUT.print(F("Distância Inicial entre Sensores (Δs): "));
  OUT.print(trapDistanceMeters, 3);
  OUT.println(F(" m"));
  OUT.print(F("Filtro Anti-Ruído: "));
  OUT.print(filterSamplesRequired);
  OUT.println(F(" amostras consecutivas"));
  OUT.println(configLoadedFromFlash ? F("Configuração: carregada da memória do Arduino")
                                    : F("Configuração: padrão (nada salvo ainda — use o index.html para salvar)"));
  printConfigJson(OUT, configLoadedFromFlash);

  // Inicializa as UARTs de Hardware conforme seu circuito
  // Sensor 1: Serial2 (Pino 17 RX2, Pino 16 TX2)
  // Sensor 2: Serial3 (Pino 15 RX3, Pino 14 TX3)
  Serial2.begin(115200);
  Serial3.begin(115200);

  delay(200);
  wakeSensors();
}

void loop() {
  // 1 e 2. Lê os dois sensores INTERCALADOS, byte a byte (Sensor 1 = Serial2, Sensor 2 = Serial3),
  // para os dois terem o mesmo atraso e o tempo medido ser igual nos dois sentidos.
  while (Serial2.available() || Serial3.available()) {
    if (Serial2.available()) parseSensorByte((uint8_t)Serial2.read(), bufA, idxA, 'A');
    if (Serial3.available()) parseSensorByte((uint8_t)Serial3.read(), bufB, idxB, 'B');
  }
  txq.pump();
  verifyCandidate();
  processaEnviosAgendados();

  // Rearme: depois de uma passagem, volta a medir só com os dois feixes livres por 150 ms.
  if (trapState == REARM) {
    if (!isBlockedA && !isBlockedB) {
      if (bothClearSinceMicros == 0) bothClearSinceMicros = micros() | 1UL;
      else if (micros() - bothClearSinceMicros > REARM_CLEAR_MICROS) {
        trapState = IDLE;
        digitalWrite(PIN_LED_ONBOARD, LOW);
      }
    } else {
      bothClearSinceMicros = 0;
    }
  }

  // 3. Processa comandos recebidos do computador pela Porta de Programação
  processSerialCommands();

  // 4. Watchdog de Timeout de Passagem Incompleta (5 segundos)
  if (trapState == WAITING_B && (micros() - triggerMicrosA > timeoutMicros)) {
    OUT.println(F("[Timeout] Objeto cortou Feixe 1 mas não atingiu Feixe 2. Passagem cancelada."));
    OUT.println(F("{\"type\":\"TIMEOUT\",\"from\":\"A\"}"));
    trapState = REARM;
    bothClearSinceMicros = 0;
    digitalWrite(PIN_LED_ONBOARD, LOW);
  } else if (trapState == WAITING_A && (micros() - triggerMicrosB > timeoutMicros)) {
    OUT.println(F("[Timeout] Objeto cortou Feixe 2 mas não atingiu Feixe 1. Passagem cancelada."));
    OUT.println(F("{\"type\":\"TIMEOUT\",\"from\":\"B\"}"));
    trapState = REARM;
    bothClearSinceMicros = 0;
    digitalWrite(PIN_LED_ONBOARD, LOW);
  }

  // 5. Cálculo de Taxa de Amostragem (Hz) a cada 1 segundo
  unsigned long nowMs = millis();
  if (nowMs - lastRateCalcMillis >= 1000UL) {
    float elapsedSec = (float)(nowMs - lastRateCalcMillis) / 1000.0f;
    rateA_Hz = (float)packetCountA / elapsedSec;
    rateB_Hz = (float)packetCountB / elapsedSec;
    packetCountA = 0;
    packetCountB = 0;
    lastRateCalcMillis = nowMs;
  }

  // 6. Telemetria Contínua para a Interface Web (10 vezes por segundo = a cada 100ms)
  if (nowMs - lastTelemetryMillis >= 100UL) {
    lastTelemetryMillis = nowMs;
    OUT.print(F("{\"type\":\"TELEMETRY\",\"distA\":"));
    OUT.print(currentDistA, 2);
    OUT.print(F(",\"distB\":"));
    OUT.print(currentDistB, 2);
    OUT.print(F(",\"validA\":"));
    OUT.print(currentValidA ? F("true") : F("false"));
    OUT.print(F(",\"validB\":"));
    OUT.print(currentValidB ? F("true") : F("false"));
    OUT.print(F(",\"blockedA\":"));
    OUT.print(isBlockedA ? F("true") : F("false"));
    OUT.print(F(",\"blockedB\":"));
    OUT.print(isBlockedB ? F("true") : F("false"));
    OUT.print(F(",\"rateA\":"));
    OUT.print((int)rateA_Hz);
    OUT.print(F(",\"rateB\":"));
    OUT.print((int)rateB_Hz);
    OUT.print(F(",\"trapState\":\""));
    OUT.print((trapState == IDLE) ? F("IDLE") : (trapState == WAITING_B) ? F("WAIT_B") : (trapState == WAITING_A) ? F("WAIT_A") : F("REARM"));
    OUT.println(F("\"}"));
  }
}
