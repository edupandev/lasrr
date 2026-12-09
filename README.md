# Velocímetro Laser de Barreira Dupla - Meskernel PTFH

Sistema de medição de velocidade de alta precisão utilizando **dois sensores LiDAR laser Meskernel PTFH** com cálculo de tempo de trânsito em hardware ($\Delta t$ em microssegundos) e velocidade ($v = \Delta s / \Delta t$), calibração de fundo (tripwire), filtro inteligente anti-ruído e tabela comparativa com a velocidade real do veículo para ajuste fino.

Suporta **Arduino Due** (Hardware Timing nativo a 84 MHz com saída pela Porta de Programação) e modo legado direto no PC (Web Serial com 2 conversores USB).

---

## Qual programa gravar no Arduino Due

- **`laser/laser.ino` (recomendado):** a medição do primeiro programa (a que funcionou melhor em campo) com **log de distâncias e passagens em texto na porta de programação**, saída serial sem travar, mesmo ponto do carro nos dois feixes (só a frente de um carro novo inicia a medição; cortes curtos e leituras fora de 3–250 km/h são descartados), antitravamento (watchdog de 4 s, sensor mudo é reativado e, se preciso, religado pelo PWR_EN), sentido configurável (A → B ou B → A), limpeza do buffer atrasado dos lasers, diagnóstico da distância lida no corte e configuração salva na memória do Arduino (lida e gravada pelo `index.html`).
- `arduino_due_dual_ptfh_speed/arduino_due_dual_ptfh_speed.ino`: versão alternativa, com leitura intercalada dos sensores, rearme com os dois feixes livres e descarte de passagens em que frente e traseira não conferem.

Os dois precisam da biblioteca **DueFlashStorage** e funcionam com o mesmo `index.html`.

---

## 1. Vantagens do Arduino Due (Alta Precisão)

| Característica | Modo PC Direto (2 Dongles USB) | Modo Arduino Due (Hardware Timing) |
|:---|:---|:---|
| **Resolução Temporal** | ~1 a 4 ms (Jitter de polling USB do PC) | **1 microssegundo (1 µs)** no clock de 84 MHz |
| **Simetria $A \to B$ vs $B \to A$** | Pode variar devido a latências separadas do SO | **Matematicamente idêntico** nos dois sentidos |
| **Processamento** | Duas portas USB assíncronas no PC | **Mesmo microcontrolador SAM3X8E** via UARTs de hardware (Serial1 e Serial2) |
| **Nível Lógico** | Requer adaptadores USB-TTL | **3.3V nativo** compatível direto com o PTFH |
| **Conexão com o PC** | 2 cabos USB | **1 único cabo USB** na Porta de Programação |

---

## 2. Esquema de Ligação Elétrica no Arduino Due (Conforme seu Circuito)

> [!IMPORTANT]
> O Arduino Due opera exclusivamente em **3.3V**. Os sensores Meskernel PTFH possuem lógica de 3.3V TTL, sendo 100% compatíveis diretamente com o Due.
> Os pinos **D2** e **D3** são configurados como saídas digitais em nível ALTO (`HIGH`) no programa para acionar o sinal `PWR_EN` e ligar os sensores.

```
       [SENSOR 1 - Feixe 1]                   [ARDUINO DUE (SAM3X8E)]
       - VCC    ───────────────> 3.3V
       - GND    ───────────────> GND
       - TX     ───────────────> Pino 17 (RX2)
       - RX     ───────────────> Pino 16 (TX2)
       - PWR_EN ───────────────> Pino 2  (D2 - Habilita Alimentação)
       Porta Serial: Serial2

       [SENSOR 2 - Feixe 2]                   [ARDUINO DUE (SAM3X8E)]
       - VCC    ───────────────> 3.3V
       - GND    ───────────────> GND
       - TX     ───────────────> Pino 15 (RX3)
       - RX     ───────────────> Pino 14 (TX3)
       - PWR_EN ───────────────> Pino 3  (D3 - Habilita Alimentação)
       Porta Serial: Serial3

       [CONEXÃO COM O PC]
       - Cabo micro-USB conectado diretamente na porta "PROGRAMMING" do Arduino Due
       - Saída Serial: Serial a 115200 bps
```

---

## Montagem com os lasers no alto e inclinados

Com os sensores no alto (ex.: 4 m) apontando para o chão em ângulo, o carro corta cada feixe **acima do chão** (capô, para-brisa), não onde o laser bate no asfalto. Para a medição dar igual nos dois sentidos:

1. **Os dois feixes precisam ficar paralelos:** mesma altura, mesmo ângulo e inclinados para o **mesmo lado**. Se um feixe estiver inclinado diferente do outro, a distância entre eles na altura do carro muda conforme o sentido e um dos sentidos mede errado.
2. **Meça Δs na altura do carro** (uns 0,8–1 m do chão), na direção da pista, e não no ponto do chão. Com feixes paralelos as duas medidas dão o mesmo valor; se derem diferente, os feixes não estão paralelos.
3. A **distância de fundo** é a distância até o chão ao longo do feixe (use `🎯 Capturar fundo agora` com a pista vazia).

---

## Proteção contra passagens falsas

Uma passagem só é aceita se:
1. o primeiro feixe ainda está cortado quando o segundo corta (um carro é maior que a distância entre os feixes);
2. depois que os dois feixes liberam, a velocidade medida pela traseira do carro (tempo entre as liberações) confere com a medida pela frente, com no máximo 35% de diferença.

Se não passar, o Arduino envia `{"type":"REJECT",...}` com o motivo e **não manda nada para a câmera**. O tempo da foto continua contado a partir do corte do segundo feixe.

---

## 3. Como Gravar o Programa no Arduino Due

1. Abra a **Arduino IDE**.
2. Abra o arquivo [`arduino_due_dual_ptfh_speed/arduino_due_dual_ptfh_speed.ino`](arduino_due_dual_ptfh_speed/arduino_due_dual_ptfh_speed.ino).
   - Instale a biblioteca **DueFlashStorage** (menu *Ferramentas → Gerenciar Bibliotecas*, busque "DueFlashStorage"). Ela guarda a configuração na memória flash do Due, que não tem EEPROM.
3. No menu **Ferramentas (Tools)**:
   - **Placa (Board):** Selecione `Arduino Due (Programming Port)` *(se não estiver instalado, vá em Gerenciador de Placas e instale o pacote "Arduino SAM Boards (32-bits ARM Cortex-M3)")*.
   - **Porta (Port):** Selecione a porta COM correspondente ao `Arduino Due (Programming Port)`.
4. Clique em **Carregar (Upload)**.
5. Quando o carregamento terminar, o programa iniciará automaticamente e a velocidade será transmitida pela porta de programação a **115200 bps**.

> [!NOTE]
> Gravar um novo programa (Upload) apaga a memória flash do Due, inclusive a configuração salva. Depois de cada Upload, abra o `index.html` e salve a configuração de novo.

---

## 4. Como Usar o Visualizador Web (`http://localhost:3333`)

O servidor do projeto roda em background na porta **3333**:
```bash
node server.js
```
Abra o navegador Google Chrome ou Microsoft Edge em: **`http://localhost:3333`**

### Configurar e deixar o Arduino marcando sozinho (painel "⚙️ Configuração do Arduino")

1. Clique em **`🔌 Conectar Arduino Due`**. O painel mostra o que já está salvo no Arduino.
2. **Distância de fundo:** com a pista vazia, clique em **`🎯 Capturar fundo agora`** ou digite os valores de **Fundo Sensor 1** e **Fundo Sensor 2**.
3. Confira a **Distância entre sensores (Δs)**, a tolerância, o filtro e o limite do alarme.
4. Clique em **`💾 Salvar no Arduino`**: grava tudo na memória do Arduino (o `🎯 Capturar fundo agora` já salva o fundo sozinho).

### Log na porta de programação (`laser/laser.ino`)

Abra o Monitor Serial da Arduino IDE (115200 bps) ou o terminal da página. O Arduino imprime:

```
DIST t=12850 A=4.00 B=4.20 cA=0 cB=0 st=IDLE        <- distância dos dois lasers (h<n> vezes por segundo; "-" = sem eco)
STATUS hzA=489 hzB=489 semEcoA=3 semEcoB=0          <- 1x por segundo: leituras/s e leituras sem eco
CORTE A t=12851234                                  <- frente do carro entrou no feixe A (µs)
PASSAGEM n=7 A->B v=48.37 km/h dt=37.212 ms ds=0.500 m
DESCARTE corte curto no feixe de entrada (nao era carro)
```

`cA`/`cB` = feixe cortado (1) ou livre (0); `st` = esperando (`IDLE`) ou cronometrando (`WAIT_B`/`WAIT_A`). A configuração continua em JSON (`{"type":"CONFIG_ALL",...}`).

### Operando com o Arduino Due:
1. No topo da página, no painel azul **Arduino Due &bull; Alta Precisão Hardware**, clique em **`🔌 Conectar Arduino Due`**.
2. Selecione a porta do Arduino Due e clique em **Conectar**.
3. **Calibrar Paredes de Fundo:**
   - Com a pista vazia, aponte os feixes para o anteparo/parede de fundo (ex: 13 metros).
   - Clique em **`🎯 Capturar Fundos no Due ('b')`** ou nos botões de captura individuais.
4. **Passagem do Carro:**
   - Ao passar pelo feixe, a velocidade é calculada em hardware com precisão de microssegundos.
   - A interface mostra o velocímetro digital, o gráfico de distância dos dois feixes e a linha na tabela de histórico.
5. **Calibração com a Velocidade Real do Carro:**
   - Na tabela de histórico, digite a velocidade real do carro no campo azul **`🚗 Vel. Real (Carro)`** (ex: `30.0` km/h).
   - O sistema calculará na hora a diferença, o erro percentual e a distância ideal entre sensores ($\Delta s$).
   - Clique no botão do assistente **`🎯 Aplicar Ajuste Calibrado em Δs`** para sincronizar o novo espaçamento calibrado diretamente para o Arduino Due!
6. **Exportação CSV:**
   - Clique em **Exportar CSV** para salvar o relatório completo com tempo em $\mu\text{s}$, velocidade medida, velocidade real e fatores de correção.

---

## 5. Comandos Seriais Disponíveis (Porta de Programação)

Você pode enviar comandos pela interface Web ou pelo Monitor Serial da Arduino IDE (115200 bps):

| Comando | Descrição | Exemplo |
|:---|:---|:---|
| `b` | Captura as distâncias atuais como parede de fundo para os sensores A e B (no `laser/laser.ino` já salva) | `b` |
| `ab` / `ba` / `r0` | Sentido que conta: só A → B / só B → A / os dois (só no `laser/laser.ino`; padrão em `SENTIDO_PADRAO` no topo do código) | `ab` |
| `d<valor>` | Ajusta a distância física entre os sensores em metros ($\Delta s$) | `d0.50` ou `d1.25` |
| `t<valor>` | Ajusta a tolerância de detecção da parede de fundo em metros | `t0.50` |
| `f<n>` | Ajusta o filtro anti-ruído em número de amostras consecutivas | `f3` |
| `w` | Envia rajada para acordar e colocar os sensores no modo contínuo de alta taxa | `w` |
| `z` | Zera o contador de passagens | `z` |
| `ga<m>` / `gb<m>` / `g<m>` | Define a distância de fundo do Sensor 1 / Sensor 2 / dos dois | `ga4.20` |
| `l<km/h>` | Limite de velocidade para o alarme | `l60` |
| `h<n>` | Linhas `DIST` do log por segundo (0 = desliga, até 100; padrão 20) (só no `laser/laser.ino`) | `h20` |
| `o<ms>` | Correção de tempo do Sensor 2 (quanto ele demora a mais que o Sensor 1 para acusar o corte); calculada pela calibração do `index.html` (só no `laser/laser.ino`) | `o2.5` |
| `s` | Salva a configuração na memória flash do Arduino | `s` |
| `k` | Mostra a configuração atual em JSON (`CONFIG_ALL`) | `k` |
| `x` | Apaga a configuração salva (volta ao padrão ao religar) | `x` |
| `?` | Exibe o menu de ajuda com todos os comandos | `?` |

## Como a velocidade é calculada (`laser/laser.ino`)

**v = Δs ÷ Δt**, onde Δt é o tempo entre a **entrada da frente do carro no feixe A** e a **entrada da frente no feixe B** (ou B → A, conforme o sentido configurado), com a correção de tempo do Sensor 2, se houver.

- A entrada é a 1ª leitura do corte, confirmada por N leituras seguidas (filtro anti-ruído).
- O horário de cada leitura é o de chegada do pacote do laser (descontando o que ainda está na fila da serial).
- Descartes: feixe de entrada liberou antes de a frente chegar no de saída, ou velocidade fora de 3–250 km/h.
- O laser lê a cada ~2 ms (~490 Hz, perto do máximo do PTFH); com Δs = 50 cm isso limita a precisão a alguns %. Use uma tolerância bem abaixo da altura do para-choque (ex.: 0,3 m) para os dois feixes pegarem o mesmo ponto da frente.
