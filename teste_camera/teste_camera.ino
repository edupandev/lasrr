/*
 * ==============================================================================
 * TESTE DE CÂMERA — DISPARO POR 1 SENSOR (ENVIA 30 km/h FIXO)
 * Plataforma: ARDUINO DUE (ARM Cortex-M3 @ 84 MHz - Atmel SAM3X8E)
 * Sensores: 1x ou 2x Meskernel PTFH LiDAR (UART 115200 bps, ~490 Hz streaming)
 * Saída para a Câmera: Porta de Programação USB (Serial a 115200 bps)
 * ==============================================================================
 *
 * PARA QUE SERVE:
 *   - Assim que 1 sensor for interrompido, envia "V+030.0\r\n" para a câmera.
 *   - Ideal para testar exatamente onde o carro está saindo na foto.
 *   - Já nasce em modo SÓ CÂMERA (manda apenas "V+030.0\r\n", sem lixo na serial)
 *     e captura o fundo sozinho ao ligar se nada tiver sido salvo na memória.
 *   - Só dispara 1 vez por passagem (espera o feixe liberar + intervalo mínimo).
 *
 * MAPA DE PINOS:
 * ------------------------------------------------------------------------------
 * SENSOR A (Feixe A):
 *   - VCC    --> 3.3V
 *   - GND    --> GND
 *   - TX     --> Arduino Due Pino 17 (RX2)
 *   - RX     --> Arduino Due Pino 16 (TX2)
 *   - PWR_EN --> Arduino Due Pino 2  (D2)
 *   - Porta Serial no Due: Serial2
 *
 * SENSOR B (Feixe B):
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
 *   - c0       : liga o log no Monitor Serial (distâncias + disparos)
 *   - c        : volta ao modo só câmera (envia apenas "V+030.0\r\n")
 *   - m0/m1/m2 : m0 = qualquer sensor (A ou B) | m1 = só A | m2 = só B
 *   - y<ms>    : atraso antes de mandar para a câmera (ex: y0, y300, y900)
 *   - b        : captura o fundo atual
 *   - t<m>     : tolerância de corte em metros (ex: t0.50 ou t0.30)
 *   - f<n>     : filtro anti-ruído em amostras (1..15, padrão 3)
 *   - r<ms>    : intervalo mínimo entre disparos (ex: r1000)
 *   - vel<kmh> : muda a velocidade fixa enviada (padrão 30)
 *   - disparo  : envia um "V+030.0\r\n" agora para testar a câmera
 *   - s / cs   : salva na memória (cs já salva em modo só câmera)
 *   - x        : apaga memória salva (ao religar, captura o fundo sozinho)
 *   - ?        : mostra ajuda e configuração atual
 * ==============================================================================
 */

#include <Arduino.h>
#include <DueFlashStorage.h>   // Gerenciador de Bibliotecas: "DueFlashStorage"

// ===================== AJUSTES RÁPIDOS (mude aqui antes de gravar) =====================
// Qual sensor dispara a câmera:
//   0 = Qualquer um dos dois (A ou B) — 1 disparo por carro, no primeiro que cortar
//   1 = Só Sensor A (Serial2)
//   2 = Só Sensor B (Serial3)
#define SENSOR_DISPARO_PADRAO 0

// Velocidade fixa enviada para a câmera (km/h) -> gera "V+030.0\r\n"
#define VELOCIDADE_TESTE_KMH 30

// Atraso (ms) entre o corte do laser e o envio para a câmera.
// 0 = envia na hora do corte (bom para ver o atraso real da câmera e ajustar depois com y<ms>).
#define ATRASO_CAMERA_PADRAO_MS 0

// true = manda APENAS "V+030.0\r\n" na Porta de Programação (pronto para ligar direto na câmera).
// Envie c0 no Monitor Serial se quiser ver as distâncias e o log.
#define SO_CAMERA_PADRAO true

// Tempo mínimo (ms) entre um disparo e o próximo (evita foto dupla no mesmo carro).
#define COOLDOWN_DISPARO_PADRAO_MS 1000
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
  float bgDistA;
  float tolA;
  float bgDistB;
  float tolB;
  uint8_t hasBgA;
  uint8_t hasBgB;
  uint8_t filterSamplesRequired;
  uint8_t sensorMode;        // 0 = qualquer (A ou B), 1 = só A, 2 = só B
  uint8_t cameraOnly;
  uint8_t reservado;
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
  float rateHz;

  bool isBlocked;
  uint8_t countBlocked;
  uint8_t countClear;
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
uint16_t testSpeedKmH         = VELOCIDADE_TESTE_KMH;
unsigned long cameraDelayMs   = ATRASO_CAMERA_PADRAO_MS;
unsigned long rearmCooldownMs = COOLDOWN_DISPARO_PADRAO_MS;
bool cameraOnly               = SO_CAMERA_PADRAO;

float bgDistA = 4.00f;
float tolA    = 0.50f;
bool hasBgA   = false;

float bgDistB = 4.00f;
float tolB    = 0.50f;
bool hasBgB   = false;

uint8_t filterSamplesRequired = 3; // Amostras seguidas (~6 ms a 490 Hz)

const float MAX_VALID_DIST_M         = 150.0f; // Acima disso (~6000 m) é "sem eco"
const unsigned long CLEAR_STABLE_MS  = 150UL;  // Feixe precisa ficar livre 150 ms antes de rearmar
const unsigned long SENSOR_STALE_MS  = 3000UL; // Se um sensor calar bloqueado, libera após 3 s

// Memória flash do Due
const uint32_t CFG_MAGIC = 0x5443414DUL; // "TCAM"
const uint32_t CFG_ADDR  = 0;
bool configLoadedFromFlash = false;

// Estado dos sensores e do disparo
SensorChannel chA = { 'A' };
SensorChannel chB = { 'B' };
EnvioCamera enviosCamera[6];

bool armed = true;
unsigned long triggerCount = 0;
unsigned long lastTriggerMillis = 0;
unsigned long clearSinceMillis = 0;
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

  if (c.bgDistA > 0.1f && c.bgDistA < MAX_VALID_DIST_M) bgDistA = c.bgDistA;
  if (c.bgDistB > 0.1f && c.bgDistB < MAX_VALID_DIST_M) bgDistB = c.bgDistB;
  hasBgA = (c.hasBgA != 0) && (bgDistA > 0.30f && bgDistA < MAX_VALID_DIST_M);
  hasBgB = (c.hasBgB != 0) && (bgDistB > 0.30f && bgDistB < MAX_VALID_DIST_M);
  if (c.tolA >= 0.05f && c.tolA <= 5.0f) tolA = c.tolA;
  if (c.tolB >= 0.05f && c.tolB <= 5.0f) tolB = c.tolB;
  if (c.filterSamplesRequired >= 1 && c.filterSamplesRequired <= 15) filterSamplesRequired = c.filterSamplesRequired;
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
  c.bgDistA = bgDistA;
  c.tolA = tolA;
  c.bgDistB = bgDistB;
  c.tolB = tolB;
  c.hasBgA = hasBgA ? 1 : 0;
  c.hasBgB = hasBgB ? 1 : 0;
  c.filterSamplesRequired = filterSamplesRequired;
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
  out.print(F("[TESTE CAMERA] sensor=")); out.print(modeText(sensorMode));
  out.print(F(" | vel=V+"));
  if (testSpeedKmH < 100) out.print('0');
  if (testSpeedKmH < 10) out.print('0');
  out.print(testSpeedKmH); out.print(F(".0"));
  out.print(F(" | atraso=")); out.print(cameraDelayMs); out.print(F("ms"));
  out.print(F(" | cooldown=")); out.print(rearmCooldownMs); out.print(F("ms"));
  out.print(F(" | soCamera=")); out.print(cameraOnly ? F("SIM") : F("NAO"));
  out.print(F(" | bgA=")); if (hasBgA) out.print(bgDistA, 2); else out.print(F("--"));
  out.print(F("m bgB=")); if (hasBgB) out.print(bgDistB, 2); else out.print(F("--"));
  out.print(F("m tol=")); out.print(tolA, 2);
  out.print(F("m filtro=")); out.print(filterSamplesRequired);
  out.print(F(" | disparos=")); out.println(triggerCount);
}

void printHelp(Print &out) {
  out.println(F("\n--- TESTE DE CAMERA (1 SENSOR -> 30 km/h) ---"));
  out.println(F("  c0         -> Mostra distancias e log no Monitor Serial"));
  out.println(F("  c          -> Modo so camera (envia apenas V+030.0)"));
  out.println(F("  m0/m1/m2   -> m0=Qualquer (A ou B) | m1=So A | m2=So B"));
  out.println(F("  y<ms>      -> Atraso do envio para a camera (ex: y0, y300, y900)"));
  out.println(F("  b          -> Captura o fundo atual"));
  out.println(F("  t<m>       -> Tolerancia de corte em metros (ex: t0.50)"));
  out.println(F("  f<n>       -> Filtro anti-ruido em amostras (1..15, padrao 3)"));
  out.println(F("  r<ms>      -> Intervalo minimo entre disparos (ex: r1000)"));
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

void powerCycleSensors() {
  digitalWrite(PIN_PWR_EN_1, LOW);
  digitalWrite(PIN_PWR_EN_2, LOW);
  delay(350);
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);
  delay(200);
  wakeSensors();
}

// Lê um pacote PTFH do buffer sem acionar disparo (usado na captura automática de fundo no boot)
bool readOneSample(Stream &port, SensorChannel &ch, float &distOut) {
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

        bool gotValid = false;
        if (calcCRC(ch.buf, totalLen - 1) == ch.buf[totalLen - 1]) {
          bool isValid = ((ch.buf[4] | (ch.buf[5] << 8)) == 1);
          uint16_t rawDist = ch.buf[6] | (ch.buf[7] << 8);
          float distM = (float)rawDist / 10.0f;
          if (isValid && distM > 0.10f && distM < MAX_VALID_DIST_M) {
            distOut = distM;
            ch.currentDist = distM;
            ch.currentValid = true;
            ch.lastPacketMs = millis();
            gotValid = true;
          }
        }
        uint8_t rem = ch.idx - totalLen;
        memmove(ch.buf, ch.buf + totalLen, rem);
        ch.idx = rem;
        if (gotValid) return true;
      } else {
        memmove(ch.buf, ch.buf + 1, ch.idx - 1);
        ch.idx--;
      }
    }
  }
  return false;
}

float computeMedian(float *arr, uint8_t n) {
  for (uint8_t i = 1; i < n; i++) {
    float key = arr[i];
    int j = (int)i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }
  return arr[n / 2];
}

// Captura automática de fundo no boot quando não há nada salvo na flash
void autoCaptureBackground() {
  const uint8_t MAX_S = 35;
  float sampA[MAX_S], sampB[MAX_S];
  uint8_t nA = 0, nB = 0;

  unsigned long startMs = millis();
  while (millis() - startMs < 1200UL) {
    float d = 0.0f;
    if (nA < MAX_S && readOneSample(Serial2, chA, d)) sampA[nA++] = d;
    if (nB < MAX_S && readOneSample(Serial3, chB, d)) sampB[nB++] = d;
    if (nA >= MAX_S && nB >= MAX_S) break;
  }

  if (nA >= 5) {
    bgDistA = computeMedian(sampA, nA);
    hasBgA = true;
  } else {
    bgDistA = 0.0f;
    hasBgA = false;
  }

  if (nB >= 5) {
    bgDistB = computeMedian(sampB, nB);
    hasBgB = true;
  } else {
    bgDistB = 0.0f;
    hasBgB = false;
  }

  // Se nenhum sensor respondeu no boot, deixa um fallback conservador de 4,00 m (sem disparo por "sem eco")
  if (!hasBgA && !hasBgB) {
    bgDistA = 4.00f;
    bgDistB = 4.00f;
  }
}

void triggerCamera(char sensorId, float distM, float bg) {
  armed = false;
  lastTriggerMillis = millis();
  clearSinceMillis = 0;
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
    OUT.print(F("m (fundo ")); OUT.print(bg, 2);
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

void parseSensorStream(Stream &port, SensorChannel &ch, float bg, float tol, bool hasBg) {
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

          float cutoff = bg - tol;
          bool isDistanceTrigger = (isValid && bg > 0.30f && distM < cutoff && distM > 0.04f);
          bool isBeamInterrupted = (hasBg && (!isValid || distM <= 0.04f));
          bool blocked = isDistanceTrigger || isBeamInterrupted;

          if (blocked) {
            ch.countClear = 0;
            if (!ch.isBlocked) {
              if (ch.countBlocked < 255) ch.countBlocked++;
              if (ch.countBlocked >= filterSamplesRequired) {
                ch.isBlocked = true;
                if (armed && sensorEnabled(ch.id)) {
                  triggerCamera(ch.id, distM, bg);
                }
              }
            }
          } else {
            ch.countBlocked = 0;
            if (ch.isBlocked && isValid && distM >= cutoff) {
              if (ch.countClear < 255) ch.countClear++;
              if (ch.countClear >= filterSamplesRequired) {
                ch.isBlocked = false;
                ch.countClear = 0;
              }
            }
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
  else if (cmd.equalsIgnoreCase("m0") || cmd.equalsIgnoreCase("m1") || cmd.equalsIgnoreCase("m2")) {
    sensorMode = (uint8_t)(cmd.charAt(1) - '0');
    OUT.print(F("[TESTE CAMERA] Sensor: ")); OUT.println(modeText(sensorMode));
  }
  else if (cmd.equalsIgnoreCase("b")) {
    if (chA.currentValid && chA.currentDist > 0.1f && chA.currentDist < MAX_VALID_DIST_M) {
      bgDistA = chA.currentDist;
      hasBgA = true;
    }
    if (chB.currentValid && chB.currentDist > 0.1f && chB.currentDist < MAX_VALID_DIST_M) {
      bgDistB = chB.currentDist;
      hasBgB = true;
    }
    OUT.print(F("[TESTE CAMERA] Fundo capturado: A="));
    if (hasBgA) OUT.print(bgDistA, 2); else OUT.print(F("--"));
    OUT.print(F("m | B="));
    if (hasBgB) OUT.print(bgDistB, 2); else OUT.print(F("--"));
    OUT.println(F("m"));
  }
  else if ((cmd.startsWith("y") || cmd.startsWith("Y")) && cmd.length() > 1 && isdigit((unsigned char)cmd.charAt(1))) {
    long v = cmd.substring(1).toInt();
    if (v >= 0 && v <= 10000) {
      cameraDelayMs = (unsigned long)v;
      OUT.print(F("[TESTE CAMERA] Atraso da camera: ")); OUT.print(cameraDelayMs); OUT.println(F(" ms"));
    }
  }
  else if (cmd.startsWith("t") || cmd.startsWith("T")) {
    float v = cmd.substring(1).toFloat();
    if (v >= 0.05f && v <= 5.0f) {
      tolA = v;
      tolB = v;
      OUT.print(F("[TESTE CAMERA] Tolerancia: ")); OUT.print(v, 2); OUT.println(F(" m"));
    }
  }
  else if (cmd.startsWith("f") || cmd.startsWith("F")) {
    int v = cmd.substring(1).toInt();
    if (v >= 1 && v <= 15) {
      filterSamplesRequired = (uint8_t)v;
      OUT.print(F("[TESTE CAMERA] Filtro: ")); OUT.print(v); OUT.println(F(" amostras"));
    }
  }
  else if (cmd.startsWith("r") || cmd.startsWith("R")) {
    long v = cmd.substring(1).toInt();
    if (v >= 100 && v <= 30000) {
      rearmCooldownMs = (unsigned long)v;
      OUT.print(F("[TESTE CAMERA] Intervalo minimo entre disparos: "));
      OUT.print(rearmCooldownMs); OUT.println(F(" ms"));
    }
  }
  else if (cmd.startsWith("vel") || cmd.startsWith("VEL")) {
    int v = cmd.substring(3).toInt();
    if (v >= 1 && v <= 999) {
      testSpeedKmH = (uint16_t)v;
      OUT.print(F("[TESTE CAMERA] Velocidade fixa: ")); OUT.print(testSpeedKmH); OUT.println(F(" km/h"));
    }
  }
  else if (cmd.equalsIgnoreCase("disparo")) {
    enviaVelocidade((int)testSpeedKmH);
    if (!cameraOnly) OUT.println(F("[TESTE CAMERA] Disparo manual enviado."));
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
    OUT.println(F("[TESTE CAMERA] Configuracao apagada (proximo boot captura fundo automatico)."));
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

const int BUFFER_ATRASADO_BYTES = 45;
void limpaBufferAtrasado(Stream &port, SensorChannel &ch) {
  if (ch.isBlocked || ch.countBlocked > 0 || ch.countClear > 0) return;
  if (port.available() <= BUFFER_ATRASADO_BYTES) return;
  while (port.available() > 9) port.read();
  ch.idx = 0;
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

  delay(800);

  Serial2.begin(115200);
  Serial3.begin(115200);
  delay(200);
  wakeSensors();

  if (!configLoadedFromFlash) {
    autoCaptureBackground();
  }

  blinkReady();

  if (!cameraOnly) {
    OUT.println(F("\n[TESTE CAMERA] Pronto! Envie '?' para comandos."));
    printStatus(OUT);
  }
}

void loop() {
  txq.pump();
  processaEnviosCamera();

  limpaBufferAtrasado(Serial2, chA);
  limpaBufferAtrasado(Serial3, chB);

  parseSensorStream(Serial2, chA, bgDistA, tolA, hasBgA);
  parseSensorStream(Serial3, chB, bgDistB, tolB, hasBgB);

  processSerialCommands();

  unsigned long nowMs = millis();

  // Se um sensor parar de mandar pacotes enquanto estava bloqueado, solta após 3 s
  if (chA.isBlocked && (nowMs - chA.lastPacketMs > SENSOR_STALE_MS)) {
    chA.isBlocked = false;
    chA.countBlocked = 0;
    chA.countClear = 0;
  }
  if (chB.isBlocked && (nowMs - chB.lastPacketMs > SENSOR_STALE_MS)) {
    chB.isBlocked = false;
    chB.countBlocked = 0;
    chB.countClear = 0;
  }

  // Desliga pulso de alarme / LED após 150 ms
  if (alarmOffMillis != 0 && (long)(nowMs - alarmOffMillis) >= 0) {
    alarmOffMillis = 0;
    digitalWrite(PIN_ALARM, LOW);
    if (!(sensorEnabled('A') && chA.isBlocked) && !(sensorEnabled('B') && chB.isBlocked)) {
      digitalWrite(PIN_LED_ONBOARD, LOW);
    }
  }

  // Rearme: só libera próximo disparo quando o(s) sensor(es) ativo(s) estiverem livres e passar o cooldown
  if (!armed) {
    bool activeBlocked = (sensorEnabled('A') && chA.isBlocked) || (sensorEnabled('B') && chB.isBlocked);
    if (activeBlocked) {
      clearSinceMillis = 0;
    } else {
      if (clearSinceMillis == 0) clearSinceMillis = nowMs;
      bool stableClear = (nowMs - clearSinceMillis) >= CLEAR_STABLE_MS;
      bool cooldownDone = (nowMs - lastTriggerMillis) >= rearmCooldownMs;
      if (stableClear && cooldownDone) {
        armed = true;
        if (alarmOffMillis == 0) digitalWrite(PIN_LED_ONBOARD, LOW);
      }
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
    OUT.print(F("m (")); OUT.print(chA.isBlocked ? F("CORTE") : F("livre"));
    OUT.print(F(", ")); OUT.print((int)chA.rateHz); OUT.print(F("Hz) | B="));
    if (chB.currentValid) OUT.print(chB.currentDist, 2); else OUT.print(F("-"));
    OUT.print(F("m (")); OUT.print(chB.isBlocked ? F("CORTE") : F("livre"));
    OUT.print(F(", ")); OUT.print((int)chB.rateHz); OUT.print(F("Hz) | "));
    OUT.println(armed ? F("ARMADO") : F("AGUARDANDO"));
  }
}
