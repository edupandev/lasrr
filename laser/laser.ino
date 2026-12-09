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
 * ==============================================================================
 */

#include <Arduino.h>
#include <DueFlashStorage.h>   // Gerenciador de Bibliotecas: "DueFlashStorage"

DueFlashStorage flashStore;

// Tipos usados como parâmetro de função ficam aqui no topo: a Arduino IDE declara as funções logo
// no começo do arquivo, e o tipo precisa já existir nesse ponto.
struct Passagem {
  bool usado; char entrada; uint32_t tE0; uint32_t dtBruto; unsigned long enviarMs;
  float kmhFrente; uint32_t dtFrente; bool overspeed;
};

// ===================== AJUSTES RÁPIDOS (mude aqui antes de gravar) =====================
// Sentido que conta: 1 = só A->B (Sensor 1 depois Sensor 2), 2 = só B->A, 0 = os dois sentidos.
// Também dá para trocar pela serial (ab / ba / r0) e salvar ('s'); o salvo na memória vale mais.
#define SENTIDO_PADRAO 1
// true: depois de capturar o fundo ('b') o Arduino salva tudo e passa a enviar SÓ a velocidade
// (V+XXX.0). Para voltar a ver tudo: comando c0.
#define SILENCIA_APOS_FUNDO true
// ========================================================================================
uint8_t sentido = SENTIDO_PADRAO;

// ===================== SAÍDA PARA A CÂMERA =====================
// Modo SÓ CÂMERA: quando true, a Porta de Programação envia APENAS "V+XXX.0"
// (todas as outras mensagens/JSON/telemetria são silenciadas). Comandos: c = liga, c0 = desliga.
bool cameraOnly = false;

// Tempo entre a passagem e o envio da velocidade para a câmera fazer a foto (ms)
unsigned long ATRASO_CAMERA_MS = 900;   // ajustável pelo index (comando y) e salvo no Arduino

class NullPrint : public Print {
 public:
  size_t write(uint8_t) { return 1; }
  size_t write(const uint8_t *, size_t n) { return n; }
};
NullPrint nullOut;

// Fila de saída SEM TRAVAR: o buffer de saída da serial do Due tem só 128 bytes. Escrevendo direto,
// a telemetria (~190 caracteres) enchia o buffer e o Arduino ficava parado esperando; nesse tempo os
// pacotes dos lasers acumulavam e eram lidos com horário atrasado, errando o tempo entre os feixes.
// Agora os textos vão para esta fila e saem aos poucos (txq.pump() no loop).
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
// ===============================================================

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
uint8_t filterSamplesRequired = 3;    // Amostras consecutivas para confirmação anti-ruído (~6ms)

// --- CONFIGURAÇÃO SALVA NA MEMÓRIA FLASH DO DUE (o Due não tem EEPROM) ---
// Formato "LAS4" (lê também LAS1/LAS2/LAS3 das versões anteriores): o index.html lê com 'k' e grava com 's' / 'cs'.
// Gravar um novo programa (Upload) apaga a flash: configure e salve de novo depois.
const uint32_t CFG_MAGIC_V1 = 0x4C415331UL;  // "LAS1"
const uint32_t CFG_MAGIC_V2 = 0x4C415332UL;  // "LAS2" (sem correção de tempo)
const uint32_t CFG_MAGIC_V3 = 0x4C415333UL;  // "LAS3" (sem sentido)
const uint32_t CFG_MAGIC = 0x4C415334UL;     // "LAS4"
const uint32_t CFG_ADDR  = 0;

// Correção de tempo entre os sensores (ms): quanto o Sensor 2 demora a mais que o Sensor 1 para
// acusar o corte. Ida (1->2) subtrai, volta (2->1) soma. Um atraso fixo assim faz o erro mudar com a
// velocidade (devagar pede uma distância, rápido pede outra) e com o sentido; o index.html calcula
// junto com a distância a partir de passagens com a velocidade real.
float sensorLagMs = 0.0f;

// Formato antigo (LAS1/LAS2), para não perder a configuração salva antes da correção de tempo.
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
  uint16_t cameraDelayMs;
  float sensorLagMs;
  uint8_t sentido;     // LAS4: 0 = os dois, 1 = A->B, 2 = B->A
  uint32_t checksum;
};
bool configLoadedFromFlash = false;

uint32_t checksumBytes(const uint8_t *p, size_t n) {
  uint32_t sum = 0x1234ABCDUL;
  for (size_t i = 0; i < n; i++) sum = (sum * 31UL) + p[i];
  return sum;
}
uint32_t configChecksum(const SavedConfig &c) { return checksumBytes((const uint8_t *)&c, offsetof(SavedConfig, checksum)); }

bool loadConfig() {
  SavedConfig c;
  memcpy(&c, flashStore.readAddress(CFG_ADDR), sizeof(c));
  if (c.magic == CFG_MAGIC_V3) {
    // LAS3 = mesmo formato sem o campo sentido (o checksum vinha logo depois de sensorLagMs).
    uint32_t ck; memcpy(&ck, (const uint8_t *)flashStore.readAddress(CFG_ADDR) + offsetof(SavedConfig, sentido), sizeof(ck));
    if (ck != checksumBytes((const uint8_t *)&c, offsetof(SavedConfig, sentido))) return false;
    c.sentido = SENTIDO_PADRAO;
    c.magic = CFG_MAGIC;
    c.checksum = configChecksum(c);
  }
  if (c.magic == CFG_MAGIC_V1 || c.magic == CFG_MAGIC_V2) {
    // Configuração salva por uma versão anterior: lê no formato antigo, correção de tempo = 0.
    SavedConfigV2 o;
    memcpy(&o, flashStore.readAddress(CFG_ADDR), sizeof(o));
    if (o.checksum != checksumBytes((const uint8_t *)&o, offsetof(SavedConfigV2, checksum))) return false;
    c.trapDistanceMeters = o.trapDistanceMeters; c.maxSpeedLimitKmH = o.maxSpeedLimitKmH;
    c.bgDistA = o.bgDistA; c.tolA = o.tolA; c.bgDistB = o.bgDistB; c.tolB = o.tolB;
    c.filterSamplesRequired = o.filterSamplesRequired; c.cameraOnly = o.cameraOnly;
    c.cameraDelayMs = (o.magic == CFG_MAGIC_V2) ? o.cameraDelayMs : (uint16_t)ATRASO_CAMERA_MS;
    c.sensorLagMs = 0.0f;
    c.sentido = SENTIDO_PADRAO;
    c.magic = CFG_MAGIC;
  } else if (c.magic != CFG_MAGIC || c.checksum != configChecksum(c)) {
    return false;
  }
  if (c.sensorLagMs > -100.0f && c.sensorLagMs < 100.0f) sensorLagMs = c.sensorLagMs;
  if (c.sentido <= 2) sentido = c.sentido;
  trapDistanceMeters = c.trapDistanceMeters;
  maxSpeedLimitKmH = c.maxSpeedLimitKmH;
  bgDistA = c.bgDistA;  tolA = c.tolA;
  bgDistB = c.bgDistB;  tolB = c.tolB;
  // fundo salvo a partir de uma leitura sem eco (~6000 m) não serve: volta ao padrão
  if (!(bgDistA > 0.1f && bgDistA < 200.0f)) bgDistA = 4.00f;
  if (!(bgDistB > 0.1f && bgDistB < 200.0f)) bgDistB = 4.00f;
  filterSamplesRequired = c.filterSamplesRequired;
  cameraOnly = c.cameraOnly != 0;
  if (c.cameraDelayMs <= 10000) ATRASO_CAMERA_MS = c.cameraDelayMs;
  return true;
}

bool saveConfig(bool cameraFlag) {
  SavedConfig c;
  memset(&c, 0, sizeof(c));
  c.magic = CFG_MAGIC;
  c.trapDistanceMeters = trapDistanceMeters;
  c.maxSpeedLimitKmH = maxSpeedLimitKmH;
  c.bgDistA = bgDistA;  c.tolA = tolA;
  c.bgDistB = bgDistB;  c.tolB = tolB;
  c.filterSamplesRequired = filterSamplesRequired;
  c.cameraOnly = cameraFlag ? 1 : 0;
  c.cameraDelayMs = (uint16_t)ATRASO_CAMERA_MS;
  c.sensorLagMs = sensorLagMs;
  c.sentido = sentido;
  c.checksum = configChecksum(c);
  return flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
}

void printConfigJson(Print &out) {
  out.print(F("{\"type\":\"CONFIG_ALL\",\"trapDist\":")); out.print(trapDistanceMeters, 4);
  out.print(F(",\"maxSpeed\":")); out.print(maxSpeedLimitKmH, 1);
  out.print(F(",\"bgA\":")); out.print(bgDistA, 3);
  out.print(F(",\"tolA\":")); out.print(tolA, 2);
  out.print(F(",\"bgB\":")); out.print(bgDistB, 3);
  out.print(F(",\"tolB\":")); out.print(tolB, 2);
  out.print(F(",\"filterSamples\":")); out.print(filterSamplesRequired);
  out.print(F(",\"cameraOnly\":")); out.print(cameraOnly ? F("true") : F("false"));
  out.print(F(",\"cameraDelayMs\":")); out.print(ATRASO_CAMERA_MS);
  out.print(F(",\"sensorLagMs\":")); out.print(sensorLagMs, 2);
  out.print(F(",\"sentido\":\"")); out.print(sentido == 1 ? F("A->B") : sentido == 2 ? F("B->A") : F("AMBOS")); out.print('"');
  out.print(F(",\"saved\":")); out.print(configLoadedFromFlash ? F("true") : F("false"));
  out.println(F("}"));
}
const unsigned long timeoutMicros = 5000000UL; // 5 segundos de timeout para passagem incompleta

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
enum TrapState { IDLE, WAITING_B, WAITING_A };
TrapState trapState = IDLE;

unsigned long triggerMicrosA = 0;
unsigned long triggerMicrosB = 0;
unsigned long clearMicrosA = 0;
unsigned long clearMicrosB = 0;
unsigned long pendingMicrosA = 0;
unsigned long pendingMicrosB = 0;
// Diagnóstico: distância lida por cada laser no 1º pacote do corte (mostra se os dois feixes
// pegaram a mesma parte do carro)
float pendingDistA = 0.0f, pendingDistB = 0.0f;
float trigDistA = 0.0f, trigDistB = 0.0f;
uint8_t countBlockedA = 0;
uint8_t countBlockedB = 0;
// Leituras sem eco: acima do alcance do PTFH ou bem além do fundo (o chão não fica mais longe que ele)
const float DIST_MAX_M = 200.0f;
const float DIST_ALEM_FUNDO_M = 2.0f;
unsigned long semEcoA = 0, semEcoB = 0;   // contadores (telemetria)
const uint8_t SEM_ECO_CORTE = 8;          // ~16 ms seguidos sem eco = corte (carro escuro)
uint8_t semEcoSeguidosA = 0, semEcoSeguidosB = 0;
unsigned long semEcoInicioA = 0, semEcoInicioB = 0;
uint8_t countClearA = 0;          // pacotes livres seguidos (o feixe só libera depois de filterSamplesRequired)
uint8_t countClearB = 0;
unsigned long pendingClearA = 0, pendingClearB = 0;

// REARME: depois de uma passagem (ou cancelamento), só mede de novo quando os DOIS feixes ficarem
// livres por REARME_MS. Assim o próximo disparo é sempre a FRENTE de um carro novo, nunca a lataria,
// o vão entre cabine e carroceria ou um reboque do mesmo veículo.
const unsigned long REARME_MS = 150;
bool armado = true;
unsigned long livresDesdeMs = 0;

// Limites de velocidade aceita (fora disso é leitura falsa e não vai para a câmera)
const float VEL_MIN_KMH = 3.0f;
const float VEL_MAX_KMH = 250.0f;

// Cada byte a 115200 bps leva 86,8 µs. O horário de um pacote é corrigido pelo que já chegou depois
// dele e ainda está na fila da serial: assim o atraso do loop não entra na medida.
const uint32_t US_POR_BYTE = 87;

// ANTITRAVAMENTO
// 1) Watchdog do Due: se o loop parar por mais de 4 s por qualquer motivo, o Arduino reinicia sozinho
//    (a configuração salva volta igual). O core chama watchdogSetup() antes do setup().
void watchdogSetup(void) { watchdogEnable(4000); }
// 2) Vigia dos sensores: sensor sem mandar pacote por SENSOR_MUDO_MS é reativado; se continuar mudo
//    depois de 3 tentativas, a alimentação dele (PWR_EN) é desligada e religada.
const unsigned long SENSOR_MUDO_MS = 1000;
unsigned long ultimoPacoteMsA = 0, ultimoPacoteMsB = 0;
unsigned long ultimaTentativaMsA = 0, ultimaTentativaMsB = 0;
uint8_t tentativasA = 0, tentativasB = 0;
// 3) Alarme sem delay(): o pino de alarme desliga sozinho depois de 120 ms
unsigned long alarmeAteMs = 0;
// 4) Comandos lidos caractere a caractere (sem readStringUntil, que espera até 1 s)
char cmdBuf[32];
uint8_t cmdLen = 0;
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

// Reativa só um sensor (o outro continua medindo)
void reativaSensor(char sensor) {
  Stream &port = (sensor == 'A') ? (Stream &)Serial2 : (Stream &)Serial3;
  uint8_t &tent = (sensor == 'A') ? tentativasA : tentativasB;
  int pino = (sensor == 'A') ? PIN_PWR_EN_1 : PIN_PWR_EN_2;
  tent++;
  if (tent > 3) {           // continua mudo: desliga e religa a alimentação dele
    digitalWrite(pino, LOW); delay(300); watchdogReset(); digitalWrite(pino, HIGH); delay(150);
    tent = 0;
  }
  port.print("O\r\n"); delay(40);
  port.write(CMD_FREQ_100HZ, sizeof(CMD_FREQ_100HZ)); delay(40);
  port.write(CMD_CONTINUOUS, sizeof(CMD_CONTINUOUS)); delay(40);
  port.print("C\r\n");
  watchdogReset();
  if (!cameraOnly) { OUT.print(F("{\"type\":\"WAKE\",\"sensor\":\"")); OUT.print(sensor); OUT.println(F("\"}")); }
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

// Envia a velocidade pela Porta de Programação no formato "V+075.0\r\n"
void enviaVelocidade(int velocidade) {
  if (velocidade < 0) velocidade = 0;
  if (velocidade > 999) velocidade = 999;
  char mensagem[12];
  sprintf(mensagem, "V+%03d.0\r\n", velocidade);
  if (cameraOnly) Serial.print(mensagem);
  else txq.print(mensagem);
}

// Envios agendados: a velocidade sai ATRASO_CAMERA_MS depois da passagem sem usar delay()
// (com delay() o Arduino pararia de ler os sensores e perderia o carro seguinte).
struct EnvioCamera { bool usado; unsigned long horaMillis; int velocidade; };
EnvioCamera enviosCamera[6];

void agendaVelocidade(int velocidade) {
  for (auto &e : enviosCamera) {
    if (!e.usado) { e.usado = true; e.horaMillis = millis() + ATRASO_CAMERA_MS; e.velocidade = velocidade; return; }
  }
  enviaVelocidade(velocidade);  // fila cheia: envia na hora
}

void processaEnviosCamera() {
  unsigned long agora = millis();
  for (auto &e : enviosCamera) {
    if (e.usado && (long)(agora - e.horaMillis) >= 0) { e.usado = false; enviaVelocidade(e.velocidade); }
  }
}

char passEntrada = 'A';
uint32_t passE0 = 0, passX0 = 0;

void rejeita(const __FlashStringHelper *motivo, float kmh) {
  if (cameraOnly) return;
  OUT.print(F("{\"type\":\"REJECT\",\"reason\":\"")); OUT.print(motivo);
  OUT.print(F("\",\"kmh\":")); OUT.print(kmh, 1); OUT.println(F("}"));
}

// Passagens aguardando o envio para a câmera (ATRASO_CAMERA_MS depois da passagem)
Passagem passagens[4];

float kmhDe(uint32_t dtCorrigidoUs) { return trapDistanceMeters / ((float)dtCorrigidoUs / 1000000.0f) * 3.6f; }

void emitePassagem(Passagem &p) {
  // Velocidade = Δs / (entrada no feixe de saída − entrada no feixe de entrada), já com a correção de tempo
  float kmh = p.kmhFrente;
  uint32_t dt = p.dtFrente;
  if (!cameraOnly) {
    OUT.print(F("{\"type\":\"PASS\",\"id\":")); OUT.print(passCounter);
    OUT.print(F(",\"kmh\":")); OUT.print(kmh, 2);
    OUT.print(F(",\"ms\":")); OUT.print(kmh / 3.6f, 2);
    OUT.print(F(",\"deltaMs\":")); OUT.print((float)dt / 1000.0f, 3);
    OUT.print(F(",\"deltaUs\":")); OUT.print((unsigned long)dt);
    OUT.print(F(",\"trapDist\":")); OUT.print(trapDistanceMeters, 3);
    OUT.print(F(",\"dir\":\"")); OUT.print(p.entrada == 'A' ? F("A->B") : F("B->A"));
    OUT.print(F("\",\"overspeed\":")); OUT.print(p.overspeed ? F("true") : F("false"));
    OUT.print(F(",\"trigDistA\":")); OUT.print(trigDistA, 2);
    OUT.print(F(",\"trigDistB\":")); OUT.print(trigDistB, 2);
    OUT.println(F("}"));
  }
  enviaVelocidade((int)(kmh + 0.5f));
}

void processaPassagens() {
  unsigned long agora = millis();
  for (auto &p : passagens) {
    if (p.usado && (long)(agora - p.enviarMs) >= 0) { p.usado = false; emitePassagem(p); return; }   // uma por volta do loop
  }
}

// Finaliza a passagem quando o segundo feixe é acionado: valida pelo 1º corte e agenda o envio
void finalizeSpeed(unsigned long deltaMicros, const char *dirCode, const char *dirDescription) {
  (void)dirCode; (void)dirDescription;
  if (deltaMicros == 0) return;
  float speed_km_h = kmhDe(deltaMicros);
  if (speed_km_h < VEL_MIN_KMH || speed_km_h > VEL_MAX_KMH) { rejeita(F("velocidade fora do limite"), speed_km_h); return; }

  passCounter++;
  lastPassMicros = micros();
  bool overspeed = (speed_km_h > maxSpeedLimitKmH);
  if (overspeed) {
    digitalWrite(PIN_ALARM, HIGH);
    digitalWrite(PIN_LED_ONBOARD, HIGH);
    alarmeAteMs = millis() + 120;   // desliga no loop, sem parar a leitura dos sensores
  }
  Passagem *slot = nullptr;
  for (auto &p : passagens) if (!p.usado) { slot = &p; break; }
  if (!slot) { enviaVelocidade((int)(speed_km_h + 0.5f)); return; }   // fila cheia: manda o do 1º corte
  slot->usado = true;
  slot->entrada = passEntrada;
  slot->tE0 = passE0;
  slot->dtBruto = passX0 - passE0;
  slot->dtFrente = deltaMicros;
  slot->kmhFrente = speed_km_h;
  slot->overspeed = overspeed;
  slot->enviarMs = millis() + ATRASO_CAMERA_MS;
}

// Fim de uma passagem (medida ou descartada): espera os dois feixes liberarem antes de medir de novo
void encerraPassagem() {
  trapState = IDLE;
  armado = false;
  digitalWrite(PIN_LED_ONBOARD, LOW);
}

// Disparo instantâneo do feixe
void onSensorTriggered(char sensor, unsigned long instantMicros) {
  // Cooldown de 350ms para evitar falsos múltiplos disparos pela lataria/reboque
  if (micros() - lastPassMicros < 350000UL) return;

  // Sentido fixo: só o sensor de entrada inicia o cronômetro. Também ignora a entrada quando o sensor
  // de saída já está cortado (é um carro na contramão terminando de passar).
  if (trapState == IDLE && !armado) return;   // ainda é o carro anterior
  if (trapState == IDLE && sentido != 0) {
    if ((sensor == 'A' && sentido == 2) || (sensor == 'B' && sentido == 1)) return;
    if ((sensor == 'A' && isBlockedB) || (sensor == 'B' && isBlockedA)) return;
  }
  digitalWrite(PIN_LED_ONBOARD, HIGH);

  if (trapState == IDLE) {
    if (sensor == 'A') { trapState = WAITING_B; triggerMicrosA = instantMicros; }
    else               { trapState = WAITING_A; triggerMicrosB = instantMicros; }
    if (!cameraOnly) {
      OUT.print(F("{\"type\":\"TRIGGER\",\"sensor\":\"")); OUT.print(sensor);
      OUT.print(F("\",\"micros\":")); OUT.print(instantMicros); OUT.println(F("}"));
    }
  } else if (trapState == WAITING_B && sensor == 'B') {
    // Ida (1->2): desconta o atraso do Sensor 2 em relação ao Sensor 1
    long corrigido = (long)(instantMicros - triggerMicrosA) - (long)(sensorLagMs * 1000.0f);
    unsigned long deltaMicros = corrigido > 0 ? (unsigned long)corrigido : 0;
    // Mesmo carro: o 1º feixe tem que continuar cortado quando a frente chega no 2º
    if (!isBlockedA) rejeita(F("feixe 1 liberou antes do 2 (nao e o mesmo carro)"), 0);
    else if (deltaMicros > 400 && deltaMicros <= timeoutMicros) {
      passEntrada = 'A'; passE0 = triggerMicrosA; passX0 = instantMicros;
      finalizeSpeed(deltaMicros, "A->B", "Sensor 1 ➔ Sensor 2 (Ida)");
    }
    encerraPassagem();
  } else if (trapState == WAITING_A && sensor == 'A') {
    // Volta (2->1): soma o atraso do Sensor 2 (o cronômetro começou atrasado)
    long corrigido = (long)(instantMicros - triggerMicrosB) + (long)(sensorLagMs * 1000.0f);
    unsigned long deltaMicros = corrigido > 0 ? (unsigned long)corrigido : 0;
    if (!isBlockedB) rejeita(F("feixe 2 liberou antes do 1 (nao e o mesmo carro)"), 0);
    else if (deltaMicros > 400 && deltaMicros <= timeoutMicros) {
      passEntrada = 'B'; passE0 = triggerMicrosB; passX0 = instantMicros;
      finalizeSpeed(deltaMicros, "B->A", "Sensor 2 ➔ Sensor 1 (Volta)");
    }
    encerraPassagem();
  }
}

void onSensorCleared(char sensor, unsigned long instantMicros) {
  if (sensor == 'A') clearMicrosA = instantMicros;
  else clearMicrosB = instantMicros;

  // O feixe de entrada liberou antes de a frente chegar no de saída: não era um carro (ruído, folha,
  // pássaro). Cancela sem medir e continua armado para o carro de verdade.
  if ((trapState == WAITING_B && sensor == 'A') || (trapState == WAITING_A && sensor == 'B')) {
    trapState = IDLE;
    if (!cameraOnly) OUT.println(F("{\"type\":\"REJECT\",\"reason\":\"corte curto no feixe de entrada (nao era carro)\",\"kmh\":0}"));
  }

  if (!isBlockedA && !isBlockedB) {
    digitalWrite(PIN_LED_ONBOARD, LOW);
  }
}

// Parser de stream binário dos sensores LiDAR
void parseSensorStream(Stream &port, uint8_t *buf, uint8_t &idx, char sensorName) {
  while (port.available()) {
    uint8_t b = port.read();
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
          // Horário em que o pacote terminou de chegar (desconta os bytes que vieram depois dele)
          unsigned long pktMicros = micros() - (unsigned long)port.available() * US_POR_BYTE;
          bool isValid = ((buf[4] | (buf[5] << 8)) == 1);
          uint16_t rawDist = buf[6] | (buf[7] << 8);
          float distM = (float)rawDist / 10.0f; // decímetros para metros

          // LEITURA SEM ECO: quando o feixe não volta (carro escuro, superfície inclinada, sol), o PTFH
          // pode mandar um valor absurdo (ex.: ~6000 m). Isso NÃO é distância: vira "sem eco".
          // Vale como feixe interrompido (igual a !isValid), nunca como feixe livre nem como fundo.
          {
            float bgSensor = (sensorName == 'A') ? bgDistA : bgDistB;
            float limite = (bgSensor > 0.30f) ? bgSensor + DIST_ALEM_FUNDO_M : DIST_MAX_M;
            if (rawDist == 0 || distM > limite || distM > DIST_MAX_M) { isValid = false; if (sensorName == 'A') semEcoA++; else semEcoB++; }
          }
          if (!isValid) distM = 0.0f;   // telemetria e gráfico mostram 0 (sem eco) em vez de 6000

          if (sensorName == 'A') { ultimoPacoteMsA = millis(); tentativasA = 0; }
          else { ultimoPacoteMsB = millis(); tentativasB = 0; }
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
          // SEM ECO (leitura inválida ou absurda): uma falha solta é IGNORADA (não corta nem libera).
          // Só vale como corte quando dura SEM_ECO_CORTE leituras seguidas (carro escuro que não
          // devolve o feixe); aí o corte conta desde a 1ª leitura sem eco.
          bool semEco = (!isValid || distM <= 0.04f);
          uint8_t &runSE = (sensorName == 'A') ? semEcoSeguidosA : semEcoSeguidosB;
          unsigned long &runSEini = (sensorName == 'A') ? semEcoInicioA : semEcoInicioB;
          uint8_t runAntes = runSE;
          int8_t estado;   // 1 = cortado, 0 = livre, -1 = neutro (não muda nada)
          if (semEco) {
            if (runSE == 0) runSEini = pktMicros;
            if (runSE < 255) runSE++;
            estado = (hasBgCalibrated && runSE >= SEM_ECO_CORTE) ? 1 : -1;
          } else {
            runSE = 0;
            estado = (distM < cutoff) ? 1 : 0;
          }

          bool &isBlocked = (sensorName == 'A') ? isBlockedA : isBlockedB;
          uint8_t &countBlocked = (sensorName == 'A') ? countBlockedA : countBlockedB;
          unsigned long &pendingMicros = (sensorName == 'A') ? pendingMicrosA : pendingMicrosB;
          uint8_t &countClear = (sensorName == 'A') ? countClearA : countClearB;
          unsigned long &pendingClear = (sensorName == 'A') ? pendingClearA : pendingClearB;

          if (estado == 1) {
            // Guarda o horário exato do 1º pacote do corte (se veio logo depois de leituras sem eco,
            // o corte começou nelas)
            if (countBlocked == 0) {
              pendingMicros = (semEco || runAntes > 0) ? runSEini : pktMicros;
              if (sensorName == 'A') pendingDistA = semEco ? 0.0f : distM;
              else pendingDistB = semEco ? 0.0f : distM;
            }
            if (semEco && countBlocked + 1 < filterSamplesRequired) countBlocked = filterSamplesRequired - 1;  // a sequência sem eco já confirmou
            if (countBlocked < 255) countBlocked++;
            countClear = 0;

            if (countBlocked >= filterSamplesRequired && !isBlocked) {
              isBlocked = true;
              if (sensorName == 'A') trigDistA = pendingDistA;
              else trigDistB = pendingDistB;
              onSensorTriggered(sensorName, pendingMicros);
            }
          } else if (estado == 0) {
            countBlocked = 0;
            if (isBlocked) {
              // Libera só depois de filterSamplesRequired pacotes livres seguidos (um reflexo do vidro
              // ou um vão curto na lataria não conta como fim do carro)
              if (countClear == 0) pendingClear = pktMicros;
              if (countClear < 255) countClear++;
              if (countClear >= filterSamplesRequired) {
                isBlocked = false;
                countClear = 0;
                onSensorCleared(sensorName, pendingClear);
              }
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
    char ch = (char)Serial.read();
    if (ch != '\n' && ch != '\r') {
      if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = ch;
      continue;
    }
    if (cmdLen == 0) continue;
    cmdBuf[cmdLen] = 0;
    cmdLen = 0;
    String cmd(cmdBuf);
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
      // só aceita leitura válida e dentro do alcance (nunca o ~6000 m de "sem eco")
      if (currentValidA && currentDistA > 0.1f && currentDistA < DIST_MAX_M) bgDistA = currentDistA;
      if (currentValidB && currentDistB > 0.1f && currentDistB < DIST_MAX_M) bgDistB = currentDistB;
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
      if (SILENCIA_APOS_FUNDO && !cameraOnly) {
        // Fundo capturado: grava tudo e passa a mandar só a velocidade (V+XXX.0). c0 volta ao normal.
        bool ok = saveConfig(true);
        if (ok) configLoadedFromFlash = true;
        OUT.print(F("{\"type\":\"SAVED\",\"cameraOnly\":true,\"quiet\":true,\"ok\":")); OUT.print(ok ? F("true") : F("false")); OUT.println(F("}"));
        txq.drain();
        cameraOnly = true;
      }
    }
    // Sentido: ab = só A->B, ba = só B->A, r0 = os dois
    else if (cmd.equalsIgnoreCase("ab") || cmd.equalsIgnoreCase("ba") || cmd.equalsIgnoreCase("r0")) {
      sentido = cmd.equalsIgnoreCase("ab") ? 1 : cmd.equalsIgnoreCase("ba") ? 2 : 0;
      trapState = IDLE;
      OUT.print(F("{\"type\":\"CONFIG\",\"sentido\":\""));
      OUT.print(sentido == 1 ? F("A->B") : sentido == 2 ? F("B->A") : F("AMBOS")); OUT.println(F("\"}"));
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
    // Ajuda (Comando '?')
    // Salvar (s), salvar e ligar modo câmera (cs), ler (k), apagar (x)
    else if (cmd.equalsIgnoreCase("s")) {
      bool ok = saveConfig(cameraOnly);
      if (ok) configLoadedFromFlash = true;
      OUT.println(ok ? F("[DUE] Configuração salva na memória do Arduino.") : F("[DUE] ERRO ao gravar a flash."));
      OUT.print(F("{\"type\":\"SAVED\",\"cameraOnly\":")); OUT.print(cameraOnly ? F("true") : F("false"));
      OUT.print(F(",\"ok\":")); OUT.print(ok ? F("true") : F("false")); OUT.println(F("}"));
    }
    else if (cmd.equalsIgnoreCase("cs")) {
      bool ok = saveConfig(true);
      if (ok) configLoadedFromFlash = true;
      OUT.print(F("{\"type\":\"SAVED\",\"cameraOnly\":true,\"ok\":")); OUT.print(ok ? F("true") : F("false")); OUT.println(F("}"));
      txq.drain();
      cameraOnly = true;
    }
    else if (cmd.equalsIgnoreCase("k")) {
      printConfigJson(OUT);
    }
    else if (cmd.equalsIgnoreCase("x")) {
      SavedConfig c; memset(&c, 0xFF, sizeof(c));
      flashStore.write(CFG_ADDR, (byte *)&c, sizeof(c));
      configLoadedFromFlash = false;
      OUT.println(F("[DUE] Configuração salva apagada."));
    }
    // Fundo digitado: ga<m> (Sensor 1), gb<m> (Sensor 2), g<m> (os dois)
    else if (cmd.startsWith("g") || cmd.startsWith("G")) {
      char which = (cmd.length() > 1) ? (char)tolower(cmd.charAt(1)) : ' ';
      bool single = (which == 'a' || which == 'b');
      float v = cmd.substring(single ? 2 : 1).toFloat();
      if (v > 0.1f && v < 100.0f) {
        if (!single || which == 'a') bgDistA = v;
        if (!single || which == 'b') bgDistB = v;
        OUT.print(F("{\"type\":\"BG_UPDATE\",\"bgA\":")); OUT.print(bgDistA, 2);
        OUT.print(F(",\"tolA\":")); OUT.print(tolA, 2);
        OUT.print(F(",\"bgB\":")); OUT.print(bgDistB, 2);
        OUT.print(F(",\"tolB\":")); OUT.print(tolB, 2); OUT.println(F("}"));
      }
    }
    // Limite do alarme (l<km/h>) e atraso da foto (y<ms>)
    else if (cmd.startsWith("l") || cmd.startsWith("L")) {
      float v = cmd.substring(1).toFloat();
      if (v > 0.0f && v < 1000.0f) {
        maxSpeedLimitKmH = v;
        OUT.print(F("{\"type\":\"CONFIG\",\"maxSpeed\":")); OUT.print(maxSpeedLimitKmH, 1); OUT.println(F("}"));
      }
    }
    // Correção de tempo do Sensor 2 em ms (o<ms>, pode ser negativa; ex: o2.5 ou o-1.8)
    else if (cmd.startsWith("o") || cmd.startsWith("O")) {
      float v = cmd.substring(1).toFloat();
      if (v > -100.0f && v < 100.0f) {
        sensorLagMs = v;
        OUT.print(F("{\"type\":\"CONFIG\",\"sensorLagMs\":")); OUT.print(sensorLagMs, 2); OUT.println(F("}"));
      }
    }
    else if (cmd.startsWith("y") || cmd.startsWith("Y")) {
      long v = cmd.substring(1).toInt();
      if (v >= 0 && v <= 10000) {
        ATRASO_CAMERA_MS = (unsigned long)v;
        OUT.print(F("{\"type\":\"CONFIG\",\"cameraDelayMs\":")); OUT.print(ATRASO_CAMERA_MS); OUT.println(F("}"));
      }
    }
    // Modo só câmera (c = liga, c0 = desliga)
    else if (cmd.equalsIgnoreCase("c") || cmd.equalsIgnoreCase("c1")) {
      cameraOnly = true;
    }
    else if (cmd.equalsIgnoreCase("c0")) {
      cameraOnly = false;
      OUT.println(F("[DUE] Modo só câmera DESLIGADO (até religar; para gravar assim, envie 's')."));
      printConfigJson(OUT);
    }
    else if (cmd.equals("?") || cmd.equalsIgnoreCase("help")) {
      OUT.println(F("\n--- COMANDOS DISPONÍVEIS NO ARDUINO DUE ---"));
      OUT.println(F("  b        -> Captura o fundo; salva e passa a enviar só a velocidade"));
      OUT.println(F("  ab / ba / r0 -> Sentido: só A->B / só B->A / os dois"));
      OUT.println(F("  d<valor> -> Ajusta distância física entre sensores (ex: d0.50)"));
      OUT.println(F("  t<valor> -> Ajusta tolerância do feixe em metros (ex: t0.50)"));
      OUT.println(F("  f<n>     -> Ajusta filtro anti-ruído em amostras (ex: f3)"));
      OUT.println(F("  w        -> Acorda e reinicializa os sensores LiDAR"));
      OUT.println(F("  p        -> Reinicia alimentação dos sensores via D2/D3 (Power Cycle)"));
      OUT.println(F("  z        -> Zera o contador de passagens"));
      OUT.println(F("  ga<m> / gb<m> / g<m> -> Fundo do Sensor 1 / 2 / ambos (ex: ga4.20)"));
      OUT.println(F("  l<km/h>  -> Limite do alarme (ex: l60)"));
      OUT.println(F("  y<ms>    -> Atraso do envio para a câmera (ex: y900)"));
      OUT.println(F("  o<ms>    -> Correção de tempo do Sensor 2 (ex: o2.5; calculada pelo index)"));
      OUT.println(F("  s        -> Salva a configuração na memória do Arduino"));
      OUT.println(F("  cs       -> Salva e liga o modo só câmera (já começa assim ao religar)"));
      OUT.println(F("  k        -> Mostra a configuração atual (JSON)"));
      OUT.println(F("  x        -> Apaga a configuração salva"));
      OUT.println(F("  c / c0   -> Liga / desliga o modo só câmera até religar"));
      OUT.println(F("-------------------------------------------\n"));
    }
  }
}

void setup() {
  // Inicializa a Porta de Programação do Arduino Due (Pinos 0 e 1 via ATmega16U2)
  Serial.begin(115200);

  // Carrega a configuração salva (fundo, Δs, tolerância, filtro, limite, atraso, modo câmera)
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

  OUT.println(F("\n[DUE] Velocímetro laser PTFH (Arduino Due). Comandos: ?"));
  OUT.println(configLoadedFromFlash ? F("Configuração: carregada da memória do Arduino")
                                    : F("Configuração: padrão (nada salvo ainda)"));
  if (!cameraOnly) printConfigJson(OUT);

  // Inicializa as UARTs de Hardware conforme seu circuito
  // Sensor 1: Serial2 (Pino 17 RX2, Pino 16 TX2)
  // Sensor 2: Serial3 (Pino 15 RX3, Pino 14 TX3)
  Serial2.begin(115200);
  Serial3.begin(115200);

  delay(200);
  wakeSensors();
  ultimoPacoteMsA = ultimoPacoteMsB = millis();
}

// LIMPA O BUFFER: com a medição parada, se um laser acumulou mais de ~5 pacotes (dados velhos),
// descarta e fica só com a leitura mais recente, para o próximo corte ter o horário certo.
const int BUFFER_ATRASADO_BYTES = 45;   // ~5 pacotes de 9 bytes (~10 ms a 490 Hz)
void limpaBufferAtrasado(Stream &port, uint8_t &idx, uint8_t countBlocked) {
  if (trapState != IDLE || countBlocked > 0) return;   // nunca durante uma medição/corte
  int n = port.available();
  if (n <= BUFFER_ATRASADO_BYTES) return;
  while (port.available() > 9) port.read();          // descarta o atrasado; o parser ressincroniza
  idx = 0;
}

void loop() {
  watchdogReset();
  unsigned long agoraMs = millis();
  if (alarmeAteMs && (long)(agoraMs - alarmeAteMs) >= 0) {
    alarmeAteMs = 0;
    digitalWrite(PIN_ALARM, LOW);
    if (trapState == IDLE) digitalWrite(PIN_LED_ONBOARD, LOW);
  }
  // Sensor mudo (sem pacote): reativa, no máximo a cada 1,5 s
  if (agoraMs - ultimoPacoteMsA > SENSOR_MUDO_MS && agoraMs - ultimaTentativaMsA > 1500) {
    ultimaTentativaMsA = agoraMs; reativaSensor('A'); idxA = 0;
  }
  if (agoraMs - ultimoPacoteMsB > SENSOR_MUDO_MS && agoraMs - ultimaTentativaMsB > 1500) {
    ultimaTentativaMsB = agoraMs; reativaSensor('B'); idxB = 0;
  }
  // Saída sem travar e envio para a câmera das velocidades cujo atraso já passou
  txq.pump();
  processaEnviosCamera();
  processaPassagens();

  // Limpa dados velhos acumulados nos buffers dos lasers (só com a medição parada)
  limpaBufferAtrasado(Serial2, idxA, countBlockedA);
  limpaBufferAtrasado(Serial3, idxB, countBlockedB);

  // 1. Processa stream de dados do Sensor 1 (Serial2 - RX2=Pino 17 / TX2=Pino 16)
  parseSensorStream(Serial2, bufA, idxA, 'A');

  // 2. Processa stream de dados do Sensor 2 (Serial3 - RX3=Pino 15 / TX3=Pino 14)
  parseSensorStream(Serial3, bufB, idxB, 'B');

  // 3. Processa comandos recebidos do computador pela Porta de Programação
  processSerialCommands();

  // Rearme: os dois feixes livres por REARME_MS
  if (!armado && trapState == IDLE) {
    if (isBlockedA || isBlockedB) livresDesdeMs = millis();
    else if (millis() - livresDesdeMs >= REARME_MS) armado = true;
  } else if (armado) {
    livresDesdeMs = millis();
  }

  // 4. Watchdog de Timeout de Passagem Incompleta (5 segundos)
  if (trapState == WAITING_B && (micros() - triggerMicrosA > timeoutMicros)) {
    if (!cameraOnly) OUT.println(F("{\"type\":\"TIMEOUT\",\"from\":\"A\"}"));
    encerraPassagem();
  } else if (trapState == WAITING_A && (micros() - triggerMicrosB > timeoutMicros)) {
    if (!cameraOnly) OUT.println(F("{\"type\":\"TIMEOUT\",\"from\":\"B\"}"));
    encerraPassagem();
  }

  // Modo silencioso / só câmera: pula taxa e telemetria (nem monta o texto)
  if (cameraOnly) return;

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

  // 6. Telemetria Contínua para a Interface Web (20 vezes por segundo, pela fila: não trava a medição)
  if (nowMs - lastTelemetryMillis >= 50UL) {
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
    OUT.print(F(",\"semEcoA\":")); OUT.print(semEcoA);
    OUT.print(F(",\"semEcoB\":")); OUT.print(semEcoB);
    OUT.print(F(",\"trapState\":\""));
    OUT.print((trapState == IDLE) ? F("IDLE") : ((trapState == WAITING_B) ? F("WAIT_B") : F("WAIT_A")));
    OUT.println(F("\"}"));
  }
}
