/*
 * ==============================================================================
 * VELOCÍMETRO LASER POR TEMPO DE PERMANÊNCIA (1 SENSOR OU MÉDIA DOS 2)
 * Plataforma: ARDUINO DUE (ARM Cortex-M3 @ 84 MHz - Atmel SAM3X8E)
 * Sensores: 1x ou 2x Meskernel PTFH LiDAR (UART 115200 bps, ~490 Hz streaming)
 * Saída de Velocidade / Telemetria: Porta de Programação USB (Serial a 115200 bps)
 * ==============================================================================
 *
 * COMO FUNCIONA:
 *   velocidade = comprimento de referência ÷ tempo de permanência no feixe
 *   - Não depende da distância entre os sensores A e B nem do sentido do carro.
 *   - Pode usar só o Sensor A (m1), só o Sensor B (m2) ou a média dos dois (m0).
 *   - Na média (m0), se só um sensor ler a passagem, usa o que leu após breve espera.
 *
 * MAPA DE PINOS:
 * ------------------------------------------------------------------------------
 * SENSOR 1 (Feixe A):
 *   - VCC    --> 3.3V
 *   - GND    --> GND
 *   - TX     --> Arduino Due Pino 17 (RX2)
 *   - RX     --> Arduino Due Pino 16 (TX2)
 *   - PWR_EN --> Arduino Due Pino 2   (D2 - Controle de Alimentação)
 *   - Porta Serial no Due: Serial2
 *
 * SENSOR 2 (Feixe B):
 *   - VCC    --> 3.3V
 *   - GND    --> GND
 *   - TX     --> Arduino Due Pino 15 (RX3)
 *   - RX     --> Arduino Due Pino 14 (TX3)
 *   - PWR_EN --> Arduino Due Pino 3   (D3 - Controle de Alimentação)
 *   - Porta Serial no Due: Serial3
 *
 * SAÍDA DE ALARME / INDICADORES:
 *   - Pino 13 --> LED Onboard do Arduino Due (acende durante detecção)
 *   - Pino 4  --> Saída Digital de Alarme / Relé / Buzzer de excesso (3.3V)
 *
 * COMUNICAÇÃO COM O COMPUTADOR / WEB APP:
 *   - Cabo micro-USB na porta "PROGRAMMING" do Arduino Due a 115200 bps
 * ==============================================================================
 */

#include <Arduino.h>
#include <DueFlashStorage.h>   // Gerenciador de Bibliotecas: "DueFlashStorage"

// ===================== AJUSTES RÁPIDOS (mude aqui antes de gravar) =====================
// Modo de sensores:
//   0 = Média dos dois sensores (A e B; se só um ler, usa o que leu)
//   1 = Só Sensor A (Serial2)
//   2 = Só Sensor B (Serial3)
// Também dá para trocar pela serial (m0 / m1 / m2) e salvar ('s'); o salvo na memória vale mais.
#define MODO_SENSORES_PADRAO 0

// Comprimento de referência do veículo/objeto em metros (usado em: v = comprimento / permanência).
// Também dá para ajustar pela serial (c4.20 ou d4.20) e pela página.
#define COMPRIMENTO_PADRAO_M 4.20f
// ========================================================================================

// Definição de tipos no topo do arquivo (compatível com protótipos automáticos da Arduino IDE)

// Fila de saída SEM TRAVAR: o buffer de saída da serial do Due tem só 128 bytes.
// Escrevendo direto, a telemetria travava o loop enquanto aguardava esvaziar.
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

// Estruturas antigas (LAS1..LAS4) para manter fundo/tolerância ao atualizar da versão anterior
struct SavedConfigV2 {
  uint32_t magic;
  float trapDistanceMeters;
  float maxSpeedLimitKmH;
  float bgDistA;
  float tolA;
  float bgDistB;
  float tolB;
  uint8_t filterSamplesRequired;
  uint8_t cameraOnly;
  uint16_t cameraDelayMs;
  uint32_t checksum;
};

struct SavedConfigV4 {
  uint32_t magic;
  float trapDistanceMeters;
  float maxSpeedLimitKmH;
  float bgDistA;
  float tolA;
  float bgDistB;
  float tolB;
  uint8_t filterSamplesRequired;
  uint8_t reservado1;
  uint16_t reservado2;
  float sensorLagMs;
  uint8_t sentido;
  uint32_t checksum;
};

// Estrutura atual (LAS5): velocidade por tempo de permanência
struct SavedConfig {
  uint32_t magic;
  float vehicleLengthMeters;
  float maxSpeedLimitKmH;
  float bgDistA;
  float tolA;
  float bgDistB;
  float tolB;
  uint8_t filterSamplesRequired;
  uint8_t sensorMode;     // 0 = média A e B, 1 = só A, 2 = só B
  uint16_t reservado;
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
  float rateHz;

  bool isBlocked;
  uint8_t countBlocked;
  uint8_t countClear;
  unsigned long pendingEnterMicros;
  unsigned long pendingClearMicros;
  unsigned long enterMicros;
  unsigned long lastExitMicros;
  bool hasExited;

  bool done;
  unsigned long dwellUs;
  unsigned long doneAtMicros;
};

DueFlashStorage flashStore;
TxQueue txq;
#define OUT txq

// Pinos conforme circuito
const int PIN_PWR_EN_1    = 2;  // D2: Habilita alimentação do Sensor A
const int PIN_PWR_EN_2    = 3;  // D3: Habilita alimentação do Sensor B
const int PIN_ALARM       = 4;  // D4: Saída digital de alarme de excesso
const int PIN_LED_ONBOARD = 13; // LED nativo da placa Due

// --- PARÂMETROS CONFIGURÁVEIS ---
float vehicleLengthMeters = COMPRIMENTO_PADRAO_M; // Comprimento de referência (metros)
uint8_t sensorMode = MODO_SENSORES_PADRAO;        // 0 = média A+B, 1 = só A, 2 = só B
float maxSpeedLimitKmH = 60.0f;                   // Limite para acionar o alarme (km/h)
float bgDistA = 4.00f;                            // Fundo do Sensor A (metros)
float tolA = 0.50f;                               // Tolerância de corte do Sensor A (metros)
float bgDistB = 4.00f;                            // Fundo do Sensor B (metros)
float tolB = 0.50f;                               // Tolerância de corte do Sensor B (metros)
uint8_t filterSamplesRequired = 3;                // Amostras seguidas p/ entrada e saída (~6 ms)

// Limites de tempo de permanência e pareamento
const unsigned long MIN_DWELL_US      = 15000UL;   // 15 ms mínimo (descarta ruído muito curto)
const unsigned long MAX_DWELL_US      = 5000000UL; // 5 s máximo (evita objeto parado/feixe travado)
const unsigned long PAIR_WAIT_US      = 600000UL;  // 600 ms esperando o 2º sensor no modo média
const unsigned long EXIT_COOLDOWN_US  = 150000UL;  // 150 ms após saída para evitar repique na traseira
const float MAX_VALID_DIST_M          = 150.0f;    // Acima disso (ex: 6000 m) é "sem eco" do PTFH

// Memória flash do Due
const uint32_t CFG_MAGIC_V1 = 0x4C415331UL; // "LAS1"
const uint32_t CFG_MAGIC_V2 = 0x4C415332UL; // "LAS2"
const uint32_t CFG_MAGIC_V3 = 0x4C415333UL; // "LAS3"
const uint32_t CFG_MAGIC_V4 = 0x4C415334UL; // "LAS4"
const uint32_t CFG_MAGIC    = 0x4C415335UL; // "LAS5"
const uint32_t CFG_ADDR     = 0;
bool configLoadedFromFlash  = false;

// Canais dos sensores
SensorChannel chA = { 'A' };
SensorChannel chB = { 'B' };

unsigned long passCounter = 0;
unsigned long lastTelemetryMillis = 0;
unsigned long lastRateCalcMillis = 0;
unsigned long alarmOffMillis = 0;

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
  const uint8_t *raw = flashStore.readAddress(CFG_ADDR);
  uint32_t magic = 0;
  memcpy(&magic, raw, sizeof(magic));

  if (magic == CFG_MAGIC) {
    SavedConfig c;
    memcpy(&c, raw, sizeof(c));
    if (c.checksum != configChecksum(c)) return false;
    if (c.vehicleLengthMeters > 0.01f && c.vehicleLengthMeters < 100.0f) vehicleLengthMeters = c.vehicleLengthMeters;
    if (c.maxSpeedLimitKmH > 0.0f && c.maxSpeedLimitKmH < 1000.0f) maxSpeedLimitKmH = c.maxSpeedLimitKmH;
    if (c.bgDistA > 0.1f && c.bgDistA < MAX_VALID_DIST_M) bgDistA = c.bgDistA;
    if (c.bgDistB > 0.1f && c.bgDistB < MAX_VALID_DIST_M) bgDistB = c.bgDistB;
    if (c.tolA >= 0.05f && c.tolA <= 5.0f) tolA = c.tolA;
    if (c.tolB >= 0.05f && c.tolB <= 5.0f) tolB = c.tolB;
    if (c.filterSamplesRequired >= 1 && c.filterSamplesRequired <= 15) filterSamplesRequired = c.filterSamplesRequired;
    if (c.sensorMode <= 2) sensorMode = c.sensorMode;
    return true;
  }

  // Migração de versões antigas (LAS1..LAS4): aproveita fundo, tolerância, filtro e limite;
  // mantém o comprimento de referência padrão (não usa os 50 cm da distância entre sensores).
  if (magic == CFG_MAGIC_V4 || magic == CFG_MAGIC_V3) {
    SavedConfigV4 o;
    memcpy(&o, raw, sizeof(o));
    size_t ckOff = (magic == CFG_MAGIC_V4) ? offsetof(SavedConfigV4, checksum) : offsetof(SavedConfigV4, sentido);
    uint32_t ck = 0;
    memcpy(&ck, raw + ckOff, sizeof(ck));
    if (ck != checksumBytes((const uint8_t *)&o, ckOff)) return false;
    if (o.bgDistA > 0.1f && o.bgDistA < MAX_VALID_DIST_M) bgDistA = o.bgDistA;
    if (o.bgDistB > 0.1f && o.bgDistB < MAX_VALID_DIST_M) bgDistB = o.bgDistB;
    if (o.tolA >= 0.05f && o.tolA <= 5.0f) tolA = o.tolA;
    if (o.tolB >= 0.05f && o.tolB <= 5.0f) tolB = o.tolB;
    if (o.maxSpeedLimitKmH > 0.0f && o.maxSpeedLimitKmH < 1000.0f) maxSpeedLimitKmH = o.maxSpeedLimitKmH;
    if (o.filterSamplesRequired >= 1 && o.filterSamplesRequired <= 15) filterSamplesRequired = o.filterSamplesRequired;
    return true;
  }

  if (magic == CFG_MAGIC_V1 || magic == CFG_MAGIC_V2) {
    SavedConfigV2 o;
    memcpy(&o, raw, sizeof(o));
    if (o.checksum != checksumBytes((const uint8_t *)&o, offsetof(SavedConfigV2, checksum))) return false;
    if (o.bgDistA > 0.1f && o.bgDistA < MAX_VALID_DIST_M) bgDistA = o.bgDistA;
    if (o.bgDistB > 0.1f && o.bgDistB < MAX_VALID_DIST_M) bgDistB = o.bgDistB;
    if (o.tolA >= 0.05f && o.tolA <= 5.0f) tolA = o.tolA;
    if (o.tolB >= 0.05f && o.tolB <= 5.0f) tolB = o.tolB;
    if (o.maxSpeedLimitKmH > 0.0f && o.maxSpeedLimitKmH < 1000.0f) maxSpeedLimitKmH = o.maxSpeedLimitKmH;
    if (o.filterSamplesRequired >= 1 && o.filterSamplesRequired <= 15) filterSamplesRequired = o.filterSamplesRequired;
    return true;
  }

  return false;
}

bool saveConfig() {
  SavedConfig c;
  memset(&c, 0, sizeof(c));
  c.magic = CFG_MAGIC;
  c.vehicleLengthMeters = vehicleLengthMeters;
  c.maxSpeedLimitKmH = maxSpeedLimitKmH;
  c.bgDistA = bgDistA;
  c.tolA = tolA;
  c.bgDistB = bgDistB;
  c.tolB = tolB;
  c.filterSamplesRequired = filterSamplesRequired;
  c.sensorMode = sensorMode;
  c.checksum = configChecksum(c);
  return flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
}

const __FlashStringHelper *modeLabel(uint8_t m) {
  if (m == 1) return F("SO_A");
  if (m == 2) return F("SO_B");
  return F("MEDIA_AB");
}

void printConfigJson(Print &out) {
  out.print(F("{\"type\":\"CONFIG_ALL\",\"vehicleLength\":")); out.print(vehicleLengthMeters, 3);
  out.print(F(",\"sensorMode\":")); out.print(sensorMode);
  out.print(F(",\"sensorModeLabel\":\"")); out.print(modeLabel(sensorMode)); out.print('"');
  out.print(F(",\"maxSpeed\":")); out.print(maxSpeedLimitKmH, 1);
  out.print(F(",\"bgA\":")); out.print(bgDistA, 3);
  out.print(F(",\"tolA\":")); out.print(tolA, 2);
  out.print(F(",\"bgB\":")); out.print(bgDistB, 3);
  out.print(F(",\"tolB\":")); out.print(tolB, 2);
  out.print(F(",\"filterSamples\":")); out.print(filterSamplesRequired);
  out.print(F(",\"saved\":")); out.print(configLoadedFromFlash ? F("true") : F("false"));
  out.println(F("}"));
}

// CRC padrão Meskernel (soma de bytes módulo 256)
uint8_t calcCRC(const uint8_t *data, uint8_t len) {
  uint16_t sum = 0;
  for (uint8_t i = 0; i < len; i++) sum += data[i];
  return (uint8_t)(sum & 0xFF);
}

void wakeSensors() {
  OUT.println(F("[DUE] Habilitando alimentação dos Sensores A e B (D2/D3 = HIGH)..."));
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);
  delay(120);

  OUT.println(F("[DUE] Ativando sensores (A em Serial2 / B em Serial3)..."));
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

  OUT.println(F("[DUE] Sensores ativados no modo contínuo!"));
  OUT.println(F("{\"type\":\"ACK\",\"msg\":\"Sensores ativados com sucesso!\"}"));
}

void powerCycleSensors() {
  OUT.println(F("[DUE] Reiniciando alimentação dos sensores (D2/D3 -> LOW -> HIGH)..."));
  digitalWrite(PIN_PWR_EN_1, LOW);
  digitalWrite(PIN_PWR_EN_2, LOW);
  delay(350);
  digitalWrite(PIN_PWR_EN_1, HIGH);
  digitalWrite(PIN_PWR_EN_2, HIGH);
  delay(200);
  wakeSensors();
}

bool sensorEnabled(char id) {
  if (sensorMode == 1) return id == 'A';
  if (sensorMode == 2) return id == 'B';
  return true;
}

void finalizeDwellSpeed(unsigned long dwellUs, unsigned long dwellUsA, unsigned long dwellUsB, const char *sourceCode) {
  float dwellSec = (float)dwellUs / 1000000.0f;
  if (dwellSec <= 0.0001f) return;

  float speed_m_s = vehicleLengthMeters / dwellSec;
  float speed_km_h = speed_m_s * 3.6f;
  float dwellMs = (float)dwellUs / 1000.0f;
  float dwellMsA = (float)dwellUsA / 1000.0f;
  float dwellMsB = (float)dwellUsB / 1000.0f;

  passCounter++;
  bool overspeed = (speed_km_h > maxSpeedLimitKmH);

  // Alarme físico sem travar o loop
  if (overspeed) {
    digitalWrite(PIN_ALARM, HIGH);
    digitalWrite(PIN_LED_ONBOARD, HIGH);
    alarmOffMillis = millis() + 150UL;
    if (alarmOffMillis == 0) alarmOffMillis = 1;
  }

  OUT.print(F("[PASSAGEM #")); OUT.print(passCounter); OUT.print(F("] "));
  if (strcmp(sourceCode, "A+B") == 0) OUT.print(F("Média A+B"));
  else if (strcmp(sourceCode, "A") == 0) OUT.print(F("Sensor A"));
  else OUT.print(F("Sensor B"));
  OUT.print(F(" | ")); OUT.print(speed_km_h, 2); OUT.print(F(" km/h | perm ")); OUT.print(dwellMs, 1); OUT.print(F(" ms"));
  if (dwellUsA > 0 && dwellUsB > 0) {
    OUT.print(F(" (A:")); OUT.print(dwellMsA, 1); OUT.print(F(" B:")); OUT.print(dwellMsB, 1); OUT.print(')');
  }
  OUT.print(F(" | comp ")); OUT.print(vehicleLengthMeters, 2); OUT.print(F(" m"));
  OUT.println(overspeed ? F(" | ACIMA DO LIMITE") : F(""));

  // JSON para a página Web
  OUT.print(F("{\"type\":\"PASS\",\"id\":")); OUT.print(passCounter);
  OUT.print(F(",\"kmh\":")); OUT.print(speed_km_h, 2);
  OUT.print(F(",\"ms\":")); OUT.print(speed_m_s, 2);
  OUT.print(F(",\"deltaMs\":")); OUT.print(dwellMs, 3);
  OUT.print(F(",\"deltaUs\":")); OUT.print(dwellUs);
  OUT.print(F(",\"dwellMsA\":")); OUT.print(dwellMsA, 1);
  OUT.print(F(",\"dwellMsB\":")); OUT.print(dwellMsB, 1);
  OUT.print(F(",\"vehicleLength\":")); OUT.print(vehicleLengthMeters, 3);
  OUT.print(F(",\"source\":\"")); OUT.print(sourceCode); OUT.print('"');
  OUT.print(F(",\"overspeed\":")); OUT.print(overspeed ? F("true") : F("false"));
  OUT.println(F("}"));
}

void onBeamEnter(SensorChannel &ch) {
  if (!sensorEnabled(ch.id)) return;

  // Se o mesmo sensor já tinha uma leitura aguardando o par e chegou outro carro, fecha a anterior
  if (sensorMode == 0 && ch.done) {
    finalizeDwellSpeed(ch.dwellUs, (ch.id == 'A') ? ch.dwellUs : 0, (ch.id == 'B') ? ch.dwellUs : 0,
                       (ch.id == 'A') ? "A" : "B");
    ch.done = false;
  }

  digitalWrite(PIN_LED_ONBOARD, HIGH);
  OUT.print(F("{\"type\":\"TRIGGER\",\"sensor\":\"")); OUT.print(ch.id);
  OUT.print(F("\",\"micros\":")); OUT.print(ch.enterMicros); OUT.println(F("}"));
}

void onBeamExit(SensorChannel &ch, unsigned long exitMicros) {
  if (!chA.isBlocked && !chB.isBlocked && alarmOffMillis == 0) {
    digitalWrite(PIN_LED_ONBOARD, LOW);
  }
  if (!sensorEnabled(ch.id)) return;

  unsigned long dwellUs = exitMicros - ch.enterMicros;
  if (dwellUs < MIN_DWELL_US || dwellUs > MAX_DWELL_US) return;

  if (sensorMode == 1) {
    finalizeDwellSpeed(dwellUs, dwellUs, 0, "A");
  } else if (sensorMode == 2) {
    finalizeDwellSpeed(dwellUs, 0, dwellUs, "B");
  } else {
    // Modo 0: Média dos dois sensores (A e B)
    ch.dwellUs = dwellUs;
    ch.done = true;
    ch.doneAtMicros = micros();
    if (chA.done && chB.done) {
      unsigned long avgUs = (chA.dwellUs + chB.dwellUs) / 2UL;
      finalizeDwellSpeed(avgUs, chA.dwellUs, chB.dwellUs, "A+B");
      chA.done = false;
      chB.done = false;
    }
  }
}

void parseSensorStream(Stream &port, SensorChannel &ch, float bg, float tol) {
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
          float distM = (float)rawDist / 10.0f; // decímetros para metros

          // Leitura absurda (~6000 m do PTFH = feixe sem retorno)
          if (isValid && distM > MAX_VALID_DIST_M) {
            isValid = false;
            distM = 0.0f;
          }

          ch.currentDist = distM;
          ch.currentValid = isValid;
          ch.packetCount++;

          float cutoff = bg - tol;
          bool hasBgCalibrated = (bg > 0.30f);
          bool isDistanceTrigger = (isValid && distM < cutoff && distM > 0.04f);
          bool isBeamInterrupted = (hasBgCalibrated && (!isValid || distM <= 0.04f));
          bool blocked = isDistanceTrigger || isBeamInterrupted;

          unsigned long nowUs = micros();
          if (blocked) {
            ch.countClear = 0;
            if (!ch.isBlocked) {
              if (ch.hasExited && (nowUs - ch.lastExitMicros < EXIT_COOLDOWN_US)) {
                ch.countBlocked = 0;
              } else {
                if (ch.countBlocked == 0) ch.pendingEnterMicros = nowUs;
                if (ch.countBlocked < 255) ch.countBlocked++;
                if (ch.countBlocked >= filterSamplesRequired) {
                  ch.isBlocked = true;
                  ch.enterMicros = ch.pendingEnterMicros;
                  onBeamEnter(ch);
                }
              }
            }
          } else {
            ch.countBlocked = 0;
            if (ch.isBlocked && isValid && distM >= cutoff) {
              if (ch.countClear == 0) ch.pendingClearMicros = nowUs;
              if (ch.countClear < 255) ch.countClear++;
              if (ch.countClear >= filterSamplesRequired) {
                ch.isBlocked = false;
                ch.countClear = 0;
                ch.lastExitMicros = nowUs;
                ch.hasExited = true;
                onBeamExit(ch, ch.pendingClearMicros);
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

  // Comprimento de referência do veículo/objeto em metros (c4.20 ou d4.20)
  if (cmd.startsWith("c") || cmd.startsWith("C") || cmd.startsWith("d") || cmd.startsWith("D")) {
    float newL = cmd.substring(1).toFloat();
    if (newL > 0.01f && newL < 100.0f) {
      vehicleLengthMeters = newL;
      OUT.print(F("[DUE] Comprimento de referência ajustado para: "));
      OUT.print(vehicleLengthMeters, 3); OUT.println(F(" m"));
      OUT.print(F("{\"type\":\"CONFIG\",\"vehicleLength\":"));
      OUT.print(vehicleLengthMeters, 3); OUT.println(F("}"));
    }
  }
  // Modo de sensores: m0 (média A+B), m1 (só A), m2 (só B)
  else if (cmd.equalsIgnoreCase("m0") || cmd.equalsIgnoreCase("m1") || cmd.equalsIgnoreCase("m2")) {
    sensorMode = (uint8_t)(cmd.charAt(1) - '0');
    chA.done = false;
    chB.done = false;
    OUT.print(F("[DUE] Modo de sensores: "));
    OUT.println(sensorMode == 1 ? F("Só Sensor A") : sensorMode == 2 ? F("Só Sensor B") : F("Média A e B"));
    OUT.print(F("{\"type\":\"CONFIG\",\"sensorMode\":")); OUT.print(sensorMode);
    OUT.print(F(",\"sensorModeLabel\":\"")); OUT.print(modeLabel(sensorMode)); OUT.println(F("\"}"));
  }
  // Captura dos Fundos Atuais (Comando 'b')
  else if (cmd.equalsIgnoreCase("b")) {
    if (chA.currentValid && chA.currentDist > 0.1f && chA.currentDist < MAX_VALID_DIST_M) bgDistA = chA.currentDist;
    if (chB.currentValid && chB.currentDist > 0.1f && chB.currentDist < MAX_VALID_DIST_M) bgDistB = chB.currentDist;
    OUT.print(F("[DUE] Fundos capturados: Sensor A = ")); OUT.print(bgDistA, 2);
    OUT.print(F(" m (corte < ")); OUT.print(bgDistA - tolA, 2);
    OUT.print(F(" m) | Sensor B = ")); OUT.print(bgDistB, 2);
    OUT.print(F(" m (corte < ")); OUT.print(bgDistB - tolB, 2); OUT.println(F(" m)"));
    OUT.print(F("{\"type\":\"BG_UPDATE\",\"bgA\":")); OUT.print(bgDistA, 2);
    OUT.print(F(",\"tolA\":")); OUT.print(tolA, 2);
    OUT.print(F(",\"bgB\":")); OUT.print(bgDistB, 2);
    OUT.print(F(",\"tolB\":")); OUT.print(tolB, 2); OUT.println(F("}"));
  }
  // Tolerância de corte (ex: t0.50)
  else if (cmd.startsWith("t") || cmd.startsWith("T")) {
    float newTol = cmd.substring(1).toFloat();
    if (newTol >= 0.05f && newTol <= 5.0f) {
      tolA = newTol;
      tolB = newTol;
      OUT.print(F("[DUE] Tolerância ajustada para: ")); OUT.print(newTol, 2); OUT.println(F(" m"));
      OUT.print(F("{\"type\":\"CONFIG\",\"tol\":")); OUT.print(newTol, 2); OUT.println(F("}"));
    }
  }
  // Filtro de amostras consecutivas (ex: f3)
  else if (cmd.startsWith("f") || cmd.startsWith("F")) {
    int newF = cmd.substring(1).toInt();
    if (newF >= 1 && newF <= 15) {
      filterSamplesRequired = (uint8_t)newF;
      OUT.print(F("[DUE] Filtro anti-ruído ajustado para: "));
      OUT.print(filterSamplesRequired); OUT.println(F(" amostras."));
      OUT.print(F("{\"type\":\"CONFIG\",\"filterSamples\":"));
      OUT.print(filterSamplesRequired); OUT.println(F("}"));
    }
  }
  // Fundo digitado: ga<m>, gb<m>, g<m>
  else if (cmd.startsWith("g") || cmd.startsWith("G")) {
    char which = (cmd.length() > 1) ? (char)tolower(cmd.charAt(1)) : ' ';
    bool single = (which == 'a' || which == 'b');
    float v = cmd.substring(single ? 2 : 1).toFloat();
    if (v > 0.1f && v < MAX_VALID_DIST_M) {
      if (!single || which == 'a') bgDistA = v;
      if (!single || which == 'b') bgDistB = v;
      OUT.print(F("{\"type\":\"BG_UPDATE\",\"bgA\":")); OUT.print(bgDistA, 2);
      OUT.print(F(",\"tolA\":")); OUT.print(tolA, 2);
      OUT.print(F(",\"bgB\":")); OUT.print(bgDistB, 2);
      OUT.print(F(",\"tolB\":")); OUT.print(tolB, 2); OUT.println(F("}"));
    }
  }
  // Limite do alarme (l<km/h>)
  else if (cmd.startsWith("l") || cmd.startsWith("L")) {
    float v = cmd.substring(1).toFloat();
    if (v > 0.0f && v < 1000.0f) {
      maxSpeedLimitKmH = v;
      OUT.print(F("{\"type\":\"CONFIG\",\"maxSpeed\":")); OUT.print(maxSpeedLimitKmH, 1); OUT.println(F("}"));
    }
  }
  else if (cmd.equalsIgnoreCase("w")) {
    wakeSensors();
  }
  else if (cmd.equalsIgnoreCase("p")) {
    powerCycleSensors();
  }
  else if (cmd.equalsIgnoreCase("z")) {
    passCounter = 0;
    OUT.println(F("[DUE] Contador de passagens zerado."));
    OUT.println(F("{\"type\":\"CONFIG\",\"passCounter\":0}"));
  }
  else if (cmd.equalsIgnoreCase("s")) {
    bool ok = saveConfig();
    if (ok) configLoadedFromFlash = true;
    OUT.println(ok ? F("[DUE] Configuração salva na memória do Arduino.") : F("[DUE] ERRO ao gravar a flash."));
    OUT.print(F("{\"type\":\"SAVED\",\"ok\":")); OUT.print(ok ? F("true") : F("false")); OUT.println(F("}"));
  }
  else if (cmd.equalsIgnoreCase("k")) {
    printConfigJson(OUT);
  }
  else if (cmd.equalsIgnoreCase("x")) {
    SavedConfig c;
    memset(&c, 0xFF, sizeof(c));
    flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
    configLoadedFromFlash = false;
    OUT.println(F("[DUE] Configuração salva apagada."));
  }
  else if (cmd.equals("?") || cmd.equalsIgnoreCase("help")) {
    OUT.println(F("\n--- COMANDOS DISPONÍVEIS NO ARDUINO DUE ---"));
    OUT.println(F("  m0 / m1 / m2 -> Modo: m0=Média A+B | m1=Só A | m2=Só B"));
    OUT.println(F("  c<m> ou d<m> -> Comprimento de referência em metros (ex: c4.20)"));
    OUT.println(F("  b            -> Captura distâncias atuais como fundo (A e B)"));
    OUT.println(F("  t<m>         -> Tolerância de corte em metros (ex: t0.50)"));
    OUT.println(F("  f<n>         -> Filtro anti-ruído em amostras (1..15, ex: f3)"));
    OUT.println(F("  ga<m>/gb<m>  -> Fundo manual do Sensor A / B (ex: ga4.20)"));
    OUT.println(F("  l<km/h>      -> Limite do alarme (ex: l60)"));
    OUT.println(F("  w            -> Acorda e reinicializa os sensores LiDAR"));
    OUT.println(F("  p            -> Reinicia alimentação dos sensores (Power Cycle)"));
    OUT.println(F("  z            -> Zera o contador de passagens"));
    OUT.println(F("  s / k / x    -> Salvar / ler / apagar configuração na flash"));
    OUT.println(F("-------------------------------------------\n"));
  }
}

// Leitura de comandos SEM TRAVAR (não usa readStringUntil)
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

// Limpa pacotes velhos dos sensores só quando o canal está livre
const int BUFFER_ATRASADO_BYTES = 45; // ~5 pacotes de 9 bytes (~10 ms a 490 Hz)
void limpaBufferAtrasado(Stream &port, SensorChannel &ch) {
  if (ch.isBlocked || ch.countBlocked > 0 || ch.countClear > 0) return;
  if (port.available() <= BUFFER_ATRASADO_BYTES) return;
  while (port.available() > 9) port.read();
  ch.idx = 0;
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

  OUT.println(F("\n[DUE] Velocímetro laser por permanência (Arduino Due). Comandos: ?"));
  OUT.println(configLoadedFromFlash ? F("Configuração: carregada da memória do Arduino")
                                    : F("Configuração: padrão (nada salvo ainda)"));
  printConfigJson(OUT);

  Serial2.begin(115200);
  Serial3.begin(115200);
  delay(200);
  wakeSensors();
}

void loop() {
  txq.pump();

  limpaBufferAtrasado(Serial2, chA);
  limpaBufferAtrasado(Serial3, chB);

  parseSensorStream(Serial2, chA, bgDistA, tolA);
  parseSensorStream(Serial3, chB, bgDistB, tolB);

  processSerialCommands();

  // Desliga alarme físico após 150 ms (sem delay)
  unsigned long nowMs = millis();
  if (alarmOffMillis != 0 && (long)(nowMs - alarmOffMillis) >= 0) {
    alarmOffMillis = 0;
    digitalWrite(PIN_ALARM, LOW);
    if (!chA.isBlocked && !chB.isBlocked) digitalWrite(PIN_LED_ONBOARD, LOW);
  }

  // No modo média (A+B): se só um sensor leu e o outro não acionou na janela de pareamento,
  // emite a velocidade usando o sensor que leu (assim funciona mesmo com 1 sensor ligado).
  if (sensorMode == 0) {
    unsigned long nowUs = micros();
    bool bBusy = chB.isBlocked && (nowUs - chB.enterMicros <= MAX_DWELL_US);
    bool aBusy = chA.isBlocked && (nowUs - chA.enterMicros <= MAX_DWELL_US);
    if (chA.done && !chB.done && !bBusy && (nowUs - chA.doneAtMicros >= PAIR_WAIT_US)) {
      finalizeDwellSpeed(chA.dwellUs, chA.dwellUs, 0, "A");
      chA.done = false;
    } else if (chB.done && !chA.done && !aBusy && (nowUs - chB.doneAtMicros >= PAIR_WAIT_US)) {
      finalizeDwellSpeed(chB.dwellUs, 0, chB.dwellUs, "B");
      chB.done = false;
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

  // Telemetria contínua para a página Web (20 vezes por segundo)
  if (nowMs - lastTelemetryMillis >= 50UL) {
    lastTelemetryMillis = nowMs;
    const __FlashStringHelper *st = F("IDLE");
    bool aAct = sensorEnabled('A') && chA.isBlocked;
    bool bAct = sensorEnabled('B') && chB.isBlocked;
    if (aAct && bAct) st = F("MEAS_AB");
    else if (aAct) st = F("MEAS_A");
    else if (bAct) st = F("MEAS_B");
    else if (sensorMode == 0 && (chA.done || chB.done)) st = F("WAIT_PAIR");

    OUT.print(F("{\"type\":\"TELEMETRY\",\"distA\":")); OUT.print(chA.currentDist, 2);
    OUT.print(F(",\"distB\":")); OUT.print(chB.currentDist, 2);
    OUT.print(F(",\"validA\":")); OUT.print(chA.currentValid ? F("true") : F("false"));
    OUT.print(F(",\"validB\":")); OUT.print(chB.currentValid ? F("true") : F("false"));
    OUT.print(F(",\"blockedA\":")); OUT.print(chA.isBlocked ? F("true") : F("false"));
    OUT.print(F(",\"blockedB\":")); OUT.print(chB.isBlocked ? F("true") : F("false"));
    OUT.print(F(",\"rateA\":")); OUT.print((int)chA.rateHz);
    OUT.print(F(",\"rateB\":")); OUT.print((int)chB.rateHz);
    OUT.print(F(",\"state\":\"")); OUT.print(st);
    OUT.print(F("\",\"mode\":")); OUT.print(sensorMode);
    OUT.println(F("}"));
  }
}
