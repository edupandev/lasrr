/*
 * ==============================================================================
 * TESTE DE CÂMERA — DISPARO DIRETO ABAIXO DE 8 m (SENSOR A -> 30 km/h)
 * Plataforma: ARDUINO DUE (ARM Cortex-M3 @ 84 MHz - Atmel SAM3X8E)
 * Sensor: Meskernel PTFH LiDAR no Sensor A (Serial2, UART 115200 bps)
 * Saída para a Câmera: Porta de Programação USB (Serial a 115200 bps)
 * ==============================================================================
 *
 * COMO FUNCIONA:
 *   - Lê somente o Sensor A (Serial2) por padrão.
 *   - Assim que 1 leitura válida ficar abaixo de 8,00 m (0,05 m .. 7,99 m),
 *     envia "V+030.0\r\n" direto para a câmera.
 *   - Leituras >= 8,00 m ou "sem eco" (~6000 m) são tratadas como pista livre
 *     (não depende de capturar fundo e evita disparo falso).
 *   - Dispara 1 vez por passagem e rearma quando voltar a ficar livre + cooldown.
 *
 * MAPA DE PINOS:
 * ------------------------------------------------------------------------------
 * SENSOR A (Feixe A — padrão):
 *   - VCC    --> 3.3V
 *   - GND    --> GND
 *   - TX     --> Arduino Due Pino 17 (RX2)
 *   - RX     --> Arduino Due Pino 16 (TX2)
 *   - PWR_EN --> Arduino Due Pino 2  (D2)
 *   - Porta Serial no Due: Serial2
 *
 * SENSOR B (opcional, se mudar para m2 ou m0):
 *   - VCC    --> 3.3V
 *   - GND    --> GND
 *   - TX     --> Arduino Due Pino 15 (RX3)
 *   - RX     --> Arduino Due Pino 14 (TX3)
 *   - PWR_EN --> Arduino Due Pino 3  (D3)
 *   - Porta Serial no Due: Serial3
 *
 * INDICADORES:
 *   - Pino 13 --> LED Onboard do Due (pisca 2x ao ficar pronto; acende no disparo)
 *   - Pino 4  --> Pulso digital de 150 ms no disparo (3.3V)
 *
 * COMANDOS OPCIONAIS PELO MONITOR SERIAL (115200 bps):
 *   - c0       : liga o log no Monitor Serial (distância ao vivo + disparos)
 *   - c        : volta ao modo só câmera (envia apenas "V+030.0\r\n")
 *   - d<m>     : distância de disparo em metros (padrão 8.00, ex: d8.0 ou d6.5)
 *   - y<ms>    : atraso antes de mandar para a câmera (padrão 0, ex: y300, y500)
 *   - r<ms>    : intervalo mínimo entre disparos (padrão 800, ex: r1000)
 *   - m1/m2/m0 : m1 = só A (padrão) | m2 = só B | m0 = qualquer um (A ou B)
 *   - vel<kmh> : muda a velocidade fixa enviada (padrão 30)
 *   - disparo  : envia um "V+030.0\r\n" agora para testar a câmera
 *   - s / cs   : salva na memória (cs já salva em modo só câmera)
 *   - k / x    : mostra status / apaga memória salva
 *   - w / p    : acorda / reinicia alimentação dos sensores
 *   - ?        : mostra ajuda e configuração atual
 * ==============================================================================
 */

#include <Arduino.h>
#include <DueFlashStorage.h>   // Gerenciador de Bibliotecas: "DueFlashStorage"

// ===================== AJUSTES RÁPIDOS (mude aqui antes de gravar) =====================
// Qual sensor dispara a câmera:
//   1 = Só Sensor A (Serial2) — PADRÃO
//   2 = Só Sensor B (Serial3)
//   0 = Qualquer um dos dois (A ou B) — 1 disparo por carro
#define SENSOR_DISPARO_PADRAO 1

// Distância máxima em metros para disparar a captura:
// qualquer leitura válida ABAIXO deste valor dispara na hora!
#define DISTANCIA_DISPARO_PADRAO_M 8.00f

// Velocidade fixa enviada para a câmera (km/h) -> gera "V+030.0\r\n"
#define VELOCIDADE_TESTE_KMH 30

// Atraso (ms) entre o corte e o envio para a câmera (0 = envia na hora).
#define ATRASO_CAMERA_PADRAO_MS 0

// true = manda APENAS "V+030.0\r\n" na Porta de Programação (pronto para ligar direto na câmera).
// Envie c0 no Monitor Serial se quiser ver a distância e o log.
#define SO_CAMERA_PADRAO true

// Tempo mínimo (ms) entre um disparo e o próximo (evita foto dupla no mesmo carro).
#define COOLDOWN_DISPARO_PADRAO_MS 800
// ========================================================================================

// Definições de tipos no topo do arquivo (compatível com protótipos automáticos da Arduino IDE)

class NullPrint : public Print {
 public:
  size_t write(uint8_t) { return 1; }
  size_t write(const uint8_t *, size_t n) { return n; }
};

class TxQueue : public Print {
 public:
  static const uint16_t N = 1024;
  uint8_t buf[N];
  uint16_t head = 0, tail = 0;
  size_t write(uint8_t c) {
    uint16_t n = (uint16_t)((head + 1) % N);
    if (n == tail) return 0;
    buf[head] = c; head = n; return 1;
  }
  void pump() {
    int room = Serial.availableForWrite();
    while (room-- > 0 && tail != head) { Serial.write(buf[tail]); tail = (uint16_t)((tail + 1) % N); }
  }
  void drain() { while (tail != head) pump(); Serial.flush(); }
};

struct SavedConfig {
  uint32_t magic;
  float triggerDistMeters;
  uint8_t sensorMode;        // 1 = só A, 2 = só B, 0 = qualquer (A ou B)
  uint8_t cameraOnly;
  uint16_t cameraDelayMs;
  uint16_t rearmCooldownMs;
  uint16_t testSpeedKmH;
  uint32_t checksum;
};

#define BUF_SIZE 64
struct SensorChannel {
  char id;
  uint8_t buf[BUF_SIZE];
  uint8_t idx;
  float currentDist;
  bool currentValid;
  unsigned long packetCount;
  unsigned long lastPacketMs;
  unsigned long lastWakeMs;
  float rateHz;
  bool isBlocked;
};

struct EnvioCamera {
  bool usado;
  unsigned long horaMillis;
  int velocidade;
};

DueFlashStorage flashStore;
NullPrint nullOut;
TxQueue txq;
#define OUT (*(cameraOnly ? (Print *)&nullOut : (Print *)&txq))

// Pinos conforme circuito
const int PIN_PWR_EN_1    = 2;  // D2: Alimentação Sensor A
const int PIN_PWR_EN_2    = 3;  // D3: Alimentação Sensor B
const int PIN_ALARM       = 4;  // D4: Pulso de disparo (3.3V)
const int PIN_LED_ONBOARD = 13; // LED nativo do Arduino Due

// --- PARÂMETROS CONFIGURÁVEIS ---
uint8_t sensorMode            = SENSOR_DISPARO_PADRAO;
float triggerDistMeters       = DISTANCIA_DISPARO_PADRAO_M;
uint16_t testSpeedKmH         = VELOCIDADE_TESTE_KMH;
unsigned long cameraDelayMs   = ATRASO_CAMERA_PADRAO_MS;
unsigned long rearmCooldownMs = COOLDOWN_DISPARO_PADRAO_MS;
bool cameraOnly               = SO_CAMERA_PADRAO;

const float MIN_VALID_DIST_M        = 0.04f;  // Descarta zero/lixo colado na lente
const float MAX_VALID_DIST_M        = 150.0f; // Acima disso (~6000 m) é "sem eco"
const unsigned long SENSOR_STALE_MS = 3000UL; // Se o sensor calar, solta bloqueio e tenta acordar

// Memória flash do Due
const uint32_t CFG_MAGIC = 0x54434133UL; // "TCA3"
const uint32_t CFG_ADDR  = 0;
bool configLoadedFromFlash = false;

// Estado dos sensores e do disparo
SensorChannel chA = { 'A' };
SensorChannel chB = { 'B' };
EnvioCamera enviosCamera[6];

bool armed = true;
unsigned long triggerCount = 0;
unsigned long lastTriggerMillis = 0;
unsigned long alarmOffMillis = 0;
unsigned long lastLogMillis = 0;
unsigned long lastRateCalcMillis = 0;

// Buffer não-bloqueante de comandos seriais
char cmdBuf[64];
uint8_t cmdLen = 0;

// Comandos do Protocolo Meskernel PTFH
const uint8_t CMD_CONTINUOUS[] = { 0xFA, 0x01, 0xFF, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0xFF };
const uint8_t CMD_FREQ_100HZ[] = { 0xFA, 0x04, 0x0A, 0x64, 0x94 };

uint32_t checksumBytes(const uint8_t *p, size_t n) {
  uint32_t sum = 0x1234ABCDUL;
  for (size_t i = 0; i < n; i++) sum = (sum * 31UL) + p[i];
  return sum;
}

uint32_t configChecksum(const SavedConfig &c) {
  return checksumBytes((const uint8_t *)&c, offsetof(SavedConfig, checksum));
}

bool loadConfig() {
  SavedConfig c;
  memcpy(&c, flashStore.readAddress(CFG_ADDR), sizeof(c));
  if (c.magic != CFG_MAGIC || c.checksum != configChecksum(c)) return false;

  if (c.triggerDistMeters >= 0.20f && c.triggerDistMeters <= MAX_VALID_DIST_M) {
    triggerDistMeters = c.triggerDistMeters;
  }
  if (c.sensorMode <= 2) sensorMode = c.sensorMode;
  cameraOnly = (c.cameraOnly != 0);
  if (c.cameraDelayMs <= 10000) cameraDelayMs = c.cameraDelayMs;
  if (c.rearmCooldownMs <= 30000) rearmCooldownMs = c.rearmCooldownMs;
  if (c.testSpeedKmH >= 1 && c.testSpeedKmH <= 999) testSpeedKmH = c.testSpeedKmH;
  return true;
}

bool saveConfig(bool camFlag) {
  SavedConfig c;
  memset(&c, 0, sizeof(c));
  c.magic = CFG_MAGIC;
  c.triggerDistMeters = triggerDistMeters;
  c.sensorMode = sensorMode;
  c.cameraOnly = camFlag ? 1 : 0;
  c.cameraDelayMs = (uint16_t)cameraDelayMs;
  c.rearmCooldownMs = (uint16_t)rearmCooldownMs;
  c.testSpeedKmH = testSpeedKmH;
  c.checksum = configChecksum(c);
  return flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
}

uint8_t calcCRC(const uint8_t *data, uint8_t len) {
  uint16_t sum = 0;
  for (uint8_t i = 0; i < len; i++) sum += data[i];
  return (uint8_t)(sum & 0xFF);
}

bool sensorEnabled(char id) {
  if (sensorMode == 1) return id == 'A';
  if (sensorMode == 2) return id == 'B';
  return true;
}

const __FlashStringHelper *modeText(uint8_t m) {
  if (m == 1) return F("So Sensor A");
  if (m == 2) return F("So Sensor B");
  return F("Qualquer (A ou B)");
}

void printStatus(Print &out) {
  out.print(F("[TESTE CAMERA] disparo < ")); out.print(triggerDistMeters, 2);
  out.print(F("m (1 leitura) | sensor=")); out.print(modeText(sensorMode));
  out.print(F(" | vel=V+"));
  if (testSpeedKmH < 100) out.print('0');
  if (testSpeedKmH < 10) out.print('0');
  out.print(testSpeedKmH); out.print(F(".0"));
  out.print(F(" | atraso=")); out.print(cameraDelayMs); out.print(F("ms"));
  out.print(F(" | cooldown=")); out.print(rearmCooldownMs); out.print(F("ms"));
  out.print(F(" | soCamera=")); out.print(cameraOnly ? F("SIM") : F("NAO"));
  out.print(F(" | disparos=")); out.println(triggerCount);
}

void printHelp(Print &out) {
  out.println(F("\n--- TESTE DE CAMERA (< 8.00 m -> 30 km/h) ---"));
  out.println(F("  c0         -> Mostra distancia ao vivo e disparos no Monitor Serial"));
  out.println(F("  c          -> Modo so camera (envia apenas V+030.0)"));
  out.println(F("  d<m>       -> Distancia de disparo em metros (ex: d8.0, d6.5)"));
  out.println(F("  y<ms>      -> Atraso do envio para a camera (ex: y0, y300, y500)"));
  out.println(F("  r<ms>      -> Intervalo minimo entre disparos (ex: r800)"));
  out.println(F("  m1/m2/m0   -> m1=So A (padrao) | m2=So B | m0=Qualquer (A ou B)"));
  out.println(F("  vel<kmh>   -> Velocidade fixa enviada (padrao 30)"));
  out.println(F("  disparo    -> Manda um V+030.0 agora para testar a camera"));
  out.println(F("  s / cs     -> Salva na memoria (cs salva em modo so camera)"));
  out.println(F("  k / x      -> Mostra status / apaga memoria salva"));
  out.println(F("  w / p      -> Acorda / reinicia alimentacao dos sensores"));
  out.println(F("---------------------------------------------\n"));
  printStatus(out);
}

// Envia a velocidade pela Porta de Programação no formato exato "V+030.0\r\n"
void enviaVelocidade(int velocidade) {
  if (velocidade < 0) velocidade = 0;
  if (velocidade > 999) velocidade = 999;
  char mensagem[12];
  sprintf(mensagem, "V+%03d.0\r\n", velocidade);
  if (cameraOnly) Serial.print(mensagem);
  else txq.print(mensagem);
}

void agendaVelocidade(int velocidade) {
  if (cameraDelayMs == 0) {
    enviaVelocidade(velocidade);
    return;
  }
  for (uint8_t i = 0; i < 6; i++) {
    if (!enviosCamera[i].usado) {
      enviosCamera[i].usado = true;
      enviosCamera[i].horaMillis = millis() + cameraDelayMs;
      enviosCamera[i].velocidade = velocidade;
      return;
    }
  }
  enviaVelocidade(velocidade);
}

void processaEnviosCamera() {
  unsigned long agora = millis();
  for (uint8_t i = 0; i < 6; i++) {
    if (enviosCamera[i].usado && (long)(agora - enviosCamera[i].horaMillis) >= 0) {
      enviosCamera[i].usado = false;
      enviaVelocidade(enviosCamera[i].velocidade);
    }
  }
}

void wakeSensors() {
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);
  delay(120);

  Serial2.print("O\r\n");
  Serial3.print("O\r\n");
  delay(60);

  Serial2.write(CMD_FREQ_100HZ, sizeof(CMD_FREQ_100HZ));
  Serial3.write(CMD_FREQ_100HZ, sizeof(CMD_FREQ_100HZ));
  delay(60);

  Serial2.write(CMD_CONTINUOUS, sizeof(CMD_CONTINUOUS));
  Serial3.write(CMD_CONTINUOUS, sizeof(CMD_CONTINUOUS));
  delay(60);

  Serial2.print("C\r\n");
  Serial3.print("C\r\n");
}

void nudgeSensor(Stream &port) {
  port.print("O\r\n");
  port.write(CMD_CONTINUOUS, sizeof(CMD_CONTINUOUS));
  port.print("C\r\n");
}

void powerCycleSensors() {
  digitalWrite(PIN_PWR_EN_1, LOW);
  digitalWrite(PIN_PWR_EN_2, LOW);
  delay(350);
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);
  delay(200);
  wakeSensors();
}

void triggerCamera(char sensorId, float distM) {
  armed = false;
  lastTriggerMillis = millis();
  triggerCount++;

  digitalWrite(PIN_LED_ONBOARD, HIGH);
  digitalWrite(PIN_ALARM, HIGH);
  alarmOffMillis = lastTriggerMillis + 150UL;
  if (alarmOffMillis == 0) alarmOffMillis = 1;

  agendaVelocidade((int)testSpeedKmH);

  if (!cameraOnly) {
    OUT.print(F("[DISPARO #")); OUT.print(triggerCount);
    OUT.print(F("] Sensor ")); OUT.print(sensorId);
    OUT.print(F(" | dist=")); OUT.print(distM, 2);
    OUT.print(F("m (< ")); OUT.print(triggerDistMeters, 2);
    OUT.print(F("m) | enviando V+"));
    if (testSpeedKmH < 100) OUT.print('0');
    if (testSpeedKmH < 10) OUT.print('0');
    OUT.print(testSpeedKmH); OUT.print(F(".0"));
    if (cameraDelayMs > 0) {
      OUT.print(F(" em ")); OUT.print(cameraDelayMs); OUT.print(F(" ms"));
    }
    OUT.println();
  }
}

void parseSensorStream(Stream &port, SensorChannel &ch) {
  while (port.available()) {
    uint8_t b = port.read();
    if (ch.idx < BUF_SIZE) ch.buf[ch.idx++] = b;
    else {
      memmove(ch.buf, ch.buf + 1, BUF_SIZE - 1);
      ch.buf[BUF_SIZE - 1] = b;
    }

    while (ch.idx >= 2) {
      if (ch.buf[0] == 0xFB && ch.buf[1] == 0x03) {
        if (ch.idx < 4) break;
        uint8_t payloadLen = ch.buf[3];
        uint8_t totalLen = 4 + payloadLen + 1;
        if (ch.idx < totalLen) break;

        if (calcCRC(ch.buf, totalLen - 1) == ch.buf[totalLen - 1]) {
          bool isValid = ((ch.buf[4] | (ch.buf[5] << 8)) == 1);
          uint16_t rawDist = ch.buf[6] | (ch.buf[7] << 8);
          float distM = (float)rawDist / 10.0f;

          if (isValid && distM > MAX_VALID_DIST_M) {
            isValid = false;
            distM = 0.0f;
          }

          ch.currentDist = distM;
          ch.currentValid = isValid;
          ch.packetCount++;
          ch.lastPacketMs = millis();

          // Regra direta: abaixou de triggerDistMeters (padrão 8,00 m) -> dispara na hora!
          bool blocked = (isValid && distM > MIN_VALID_DIST_M && distM < triggerDistMeters);
          ch.isBlocked = blocked;

          if (blocked && armed && sensorEnabled(ch.id)) {
            triggerCamera(ch.id, distM);
          }
        }
        uint8_t rem = ch.idx - totalLen;
        memmove(ch.buf, ch.buf + totalLen, rem);
        ch.idx = rem;
      } else {
        memmove(ch.buf, ch.buf + 1, ch.idx - 1);
        ch.idx--;
      }
    }
  }
}

void executeCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd.equalsIgnoreCase("c0")) {
    cameraOnly = false;
    txq.println(F("[TESTE CAMERA] Log LIGADO (para voltar ao modo so camera, envie 'c')."));
    printStatus(txq);
  }
  else if (cmd.equalsIgnoreCase("c") || cmd.equalsIgnoreCase("c1")) {
    txq.drain();
    cameraOnly = true;
  }
  else if (cmd.equalsIgnoreCase("disparo")) {
    enviaVelocidade((int)testSpeedKmH);
    if (!cameraOnly) OUT.println(F("[TESTE CAMERA] Disparo manual enviado."));
  }
  else if ((cmd.startsWith("d") || cmd.startsWith("D")) && cmd.length() > 1 && isdigit((unsigned char)cmd.charAt(1))) {
    float v = cmd.substring(1).toFloat();
    if (v >= 0.20f && v <= MAX_VALID_DIST_M) {
      triggerDistMeters = v;
      OUT.print(F("[TESTE CAMERA] Distancia de disparo: < "));
      OUT.print(triggerDistMeters, 2); OUT.println(F(" m"));
    }
  }
  else if (cmd.equalsIgnoreCase("m0") || cmd.equalsIgnoreCase("m1") || cmd.equalsIgnoreCase("m2")) {
    sensorMode = (uint8_t)(cmd.charAt(1) - '0');
    OUT.print(F("[TESTE CAMERA] Sensor: ")); OUT.println(modeText(sensorMode));
  }
  else if ((cmd.startsWith("y") || cmd.startsWith("Y")) && cmd.length() > 1 && isdigit((unsigned char)cmd.charAt(1))) {
    long v = cmd.substring(1).toInt();
    if (v >= 0 && v <= 10000) {
      cameraDelayMs = (unsigned long)v;
      OUT.print(F("[TESTE CAMERA] Atraso da camera: ")); OUT.print(cameraDelayMs); OUT.println(F(" ms"));
    }
  }
  else if ((cmd.startsWith("r") || cmd.startsWith("R")) && cmd.length() > 1 && isdigit((unsigned char)cmd.charAt(1))) {
    long v = cmd.substring(1).toInt();
    if (v >= 100 && v <= 30000) {
      rearmCooldownMs = (unsigned long)v;
      OUT.print(F("[TESTE CAMERA] Intervalo minimo entre disparos: "));
      OUT.print(rearmCooldownMs); OUT.println(F(" ms"));
    }
  }
  else if ((cmd.startsWith("vel") || cmd.startsWith("VEL")) && cmd.length() > 3) {
    int v = cmd.substring(3).toInt();
    if (v >= 1 && v <= 999) {
      testSpeedKmH = (uint16_t)v;
      OUT.print(F("[TESTE CAMERA] Velocidade fixa: ")); OUT.print(testSpeedKmH); OUT.println(F(" km/h"));
    }
  }
  else if (cmd.equalsIgnoreCase("s")) {
    bool ok = saveConfig(cameraOnly);
    if (ok) configLoadedFromFlash = true;
    OUT.println(ok ? F("[TESTE CAMERA] Configuracao salva na memoria.") : F("[TESTE CAMERA] ERRO ao salvar."));
  }
  else if (cmd.equalsIgnoreCase("cs")) {
    bool ok = saveConfig(true);
    if (ok) configLoadedFromFlash = true;
    if (!cameraOnly) {
      txq.println(ok ? F("[TESTE CAMERA] Salvo em modo so camera.") : F("[TESTE CAMERA] ERRO ao salvar."));
      txq.drain();
    }
    cameraOnly = true;
  }
  else if (cmd.equalsIgnoreCase("x")) {
    SavedConfig c;
    memset(&c, 0xFF, sizeof(c));
    flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
    configLoadedFromFlash = false;
    OUT.println(F("[TESTE CAMERA] Configuracao apagada (proximo boot volta aos padroes)."));
  }
  else if (cmd.equalsIgnoreCase("w")) {
    wakeSensors();
    OUT.println(F("[TESTE CAMERA] Sensores reativados."));
  }
  else if (cmd.equalsIgnoreCase("p")) {
    powerCycleSensors();
    OUT.println(F("[TESTE CAMERA] Alimentacao dos sensores reiniciada."));
  }
  else if (cmd.equalsIgnoreCase("k")) {
    printStatus(txq);
    txq.drain();
  }
  else if (cmd.equals("?") || cmd.equalsIgnoreCase("help")) {
    printHelp(txq);
    txq.drain();
  }
}

void processSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        executeCommand(String(cmdBuf));
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

void blinkReady() {
  for (uint8_t i = 0; i < 2; i++) {
    digitalWrite(PIN_LED_ONBOARD, HIGH);
    delay(80);
    digitalWrite(PIN_LED_ONBOARD, LOW);
    delay(80);
  }
}

void setup() {
  Serial.begin(115200);
  configLoadedFromFlash = loadConfig();

  pinMode(PIN_PWR_EN_1, OUTPUT);
  pinMode(PIN_PWR_EN_2, OUTPUT);
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);

  pinMode(PIN_ALARM, OUTPUT);
  pinMode(PIN_LED_ONBOARD, OUTPUT);
  digitalWrite(PIN_ALARM, LOW);
  digitalWrite(PIN_LED_ONBOARD, LOW);

  delay(1200);

  Serial2.begin(115200);
  Serial3.begin(115200);
  delay(200);
  wakeSensors();

  unsigned long nowMs = millis();
  chA.lastWakeMs = nowMs;
  chB.lastWakeMs = nowMs;

  blinkReady();

  if (!cameraOnly) {
    OUT.println(F("\n[TESTE CAMERA] Pronto (< 8.00 m -> V+030.0)! Envie '?' para comandos."));
    printStatus(OUT);
  }
}

void loop() {
  txq.pump();
  processaEnviosCamera();

  if (sensorEnabled('A')) parseSensorStream(Serial2, chA);
  if (sensorEnabled('B')) parseSensorStream(Serial3, chB);

  processSerialCommands();

  unsigned long nowMs = millis();

  // Se o sensor ativo parar de mandar pacotes, solta bloqueio e tenta acordar sem travar
  if (sensorEnabled('A') && (nowMs - chA.lastPacketMs > SENSOR_STALE_MS)) {
    chA.isBlocked = false;
    if (nowMs - chA.lastWakeMs >= SENSOR_STALE_MS) {
      chA.lastWakeMs = nowMs;
      nudgeSensor(Serial2);
    }
  }
  if (sensorEnabled('B') && (nowMs - chB.lastPacketMs > SENSOR_STALE_MS)) {
    chB.isBlocked = false;
    if (nowMs - chB.lastWakeMs >= SENSOR_STALE_MS) {
      chB.lastWakeMs = nowMs;
      nudgeSensor(Serial3);
    }
  }

  // Desliga pulso de alarme / LED após 150 ms
  if (alarmOffMillis != 0 && (long)(nowMs - alarmOffMillis) >= 0) {
    alarmOffMillis = 0;
    digitalWrite(PIN_ALARM, LOW);
    if (!(sensorEnabled('A') && chA.isBlocked) && !(sensorEnabled('B') && chB.isBlocked)) {
      digitalWrite(PIN_LED_ONBOARD, LOW);
    }
  }

  // Rearme simples: leitura voltou >= 8,00 m (ou sem eco) e passou o cooldown -> armado
  if (!armed) {
    bool activeBlocked = (sensorEnabled('A') && chA.isBlocked) || (sensorEnabled('B') && chB.isBlocked);
    if (!activeBlocked && (nowMs - lastTriggerMillis) >= rearmCooldownMs) {
      armed = true;
      if (alarmOffMillis == 0) digitalWrite(PIN_LED_ONBOARD, LOW);
    }
  }

  // Taxa de amostragem (Hz) a cada 1 segundo
  if (nowMs - lastRateCalcMillis >= 1000UL) {
    float elapsedSec = (float)(nowMs - lastRateCalcMillis) / 1000.0f;
    chA.rateHz = (float)chA.packetCount / elapsedSec;
    chB.rateHz = (float)chB.packetCount / elapsedSec;
    chA.packetCount = 0;
    chB.packetCount = 0;
    lastRateCalcMillis = nowMs;
  }

  // Log simples de distâncias (só quando modo só câmera está desligado com 'c0')
  if (!cameraOnly && (nowMs - lastLogMillis >= 200UL)) {
    lastLogMillis = nowMs;
    OUT.print(F("DIST A="));
    if (chA.currentValid) OUT.print(chA.currentDist, 2); else OUT.print(F("-"));
    OUT.print(F("m (<")); OUT.print(triggerDistMeters, 2);
    OUT.print(F("m, ")); OUT.print(chA.isBlocked ? F("CORTE") : F("livre"));
    OUT.print(F(", ")); OUT.print((int)chA.rateHz); OUT.print(F("Hz) | "));
    OUT.println(armed ? F("ARMADO") : F("AGUARDANDO"));
  }
}
