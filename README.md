# Velocímetro Laser de Barreira Dupla - Meskernel PTFH

Sistema de medição de velocidade de alta precisão utilizando **dois sensores LiDAR laser Meskernel PTFH** com cálculo de tempo de trânsito em hardware ($\Delta t$ em microssegundos) e velocidade ($v = \Delta s / \Delta t$), calibração de fundo (tripwire), filtro inteligente anti-ruído e tabela comparativa com a velocidade real do veículo para ajuste fino.

Suporta **Arduino Due** (Hardware Timing nativo a 84 MHz com saída pela Porta de Programação) e modo legado direto no PC (Web Serial com 2 conversores USB).

---

## Qual programa gravar no Arduino Due

- **`laser/laser.ino` (recomendado):** a medição do primeiro programa (a que funcionou melhor em campo) com saída `V+XXX.0` para a câmera depois do atraso da foto, modo só câmera, saída serial sem travar, mesmo ponto do carro nos dois feixes (só a frente de um carro novo inicia a medição; cortes curtos e leituras fora de 3–250 km/h são descartados), antitravamento (watchdog de 4 s, sensor mudo é reativado e, se preciso, religado pelo PWR_EN), sentido configurável (A → B ou B → A), modo silencioso depois de capturar o fundo, limpeza do buffer atrasado dos lasers, diagnóstico da distância lida no corte e configuração salva na memória do Arduino (lida e gravada pelo `index.html`).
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
4. Escolha:
   - **`💾 Salvar no Arduino`** – grava tudo na memória do Arduino;
   - **`📷 Salvar e iniciar: só dados para a câmera`** – grava tudo e liga o modo só câmera. O Arduino passa a enviar **apenas** `V+XXX.0` e, toda vez que for ligado, já começa a marcar nesse modo, sem precisar do computador.
5. Para voltar ao modo normal: conecte de novo e clique em **`↩️ Desligar modo câmera`**.

> Ao conectar, o painel tira o Arduino do modo câmera só enquanto você configura (`c0`, que não é gravado). Se desconectar sem salvar, ao religar ele volta ao que estava salvo.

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
| `b` | Captura as distâncias atuais como parede de fundo para os sensores A e B. No `laser/laser.ino` também **salva tudo e passa a enviar só a velocidade** (`V+XXX.0`); `c0` volta a mostrar tudo | `b` |
| `ab` / `ba` / `r0` | Sentido que conta: só A → B / só B → A / os dois (só no `laser/laser.ino`; padrão em `SENTIDO_PADRAO` no topo do código) | `ab` |
| `d<valor>` | Ajusta a distância física entre os sensores em metros ($\Delta s$) | `d0.50` ou `d1.25` |
| `t<valor>` | Ajusta a tolerância de detecção da parede de fundo em metros | `t0.50` |
| `f<n>` | Ajusta o filtro anti-ruído em número de amostras consecutivas | `f3` |
| `w` | Envia rajada para acordar e colocar os sensores no modo contínuo de alta taxa | `w` |
| `z` | Zera o contador de passagens | `z` |
| `ga<m>` / `gb<m>` / `g<m>` | Define a distância de fundo do Sensor 1 / Sensor 2 / dos dois | `ga4.20` |
| `l<km/h>` | Limite de velocidade para o alarme | `l60` |
| `y<ms>` | Atraso entre a passagem e o envio de `V+XXX.0` para a câmera fazer a foto (padrão 900; `y0` = na hora) | `y900` |
| `o<ms>` | Correção de tempo do Sensor 2 (quanto ele demora a mais que o Sensor 1 para acusar o corte); calculada pela calibração do `index.html` (só no `laser/laser.ino`) | `o2.5` |
| `s` | Salva a configuração na memória flash do Arduino | `s` |
| `cs` | Salva e liga o modo só câmera (já começa assim ao religar) | `cs` |
| `c` / `c0` | Liga / desliga o modo só câmera até o próximo religamento | `c0` |
| `k` | Mostra a configuração atual em JSON (`CONFIG_ALL`) | `k` |
| `x` | Apaga a configuração salva (volta ao padrão ao religar) | `x` |
| `?` | Exibe o menu de ajuda com todos os comandos | `?` |

## Precisão: mesmo ponto do carro com Δs = 50 cm

Os lasers leem a cada ~2 ms (490 Hz; o PTFH vai até ~500 Hz), então só o 1º corte pode chegar até 2 ms atrasado, o que com Δs = 50 cm dá vários % de erro. E se o para-choque ficar perto do limite de corte, um feixe pega o para-choque e o outro só o capô.

Por isso o `laser/laser.ino` guarda as últimas leituras dos dois lasers e, antes de mandar a velocidade (no atraso da foto), procura o deslocamento de tempo em que o **desenho do carro inteiro** (para-choque, capô, para-brisa, teto, traseira) no laser de entrada bate com o do laser de saída. Se o desenho não bater, fica com o tempo do 1º corte. O JSON `PASS` traz `kmh` (final), `kmhFrente` (só o 1º corte) e `perfil` (true quando o refino foi usado).

Simulação do sketch com 34 carros de 20 a 120 km/h, Δs = 50 cm, tolerância 0,5 m:

| Ruído da leitura | Só 1º corte: maior erro / típico | Com perfil: maior erro / típico |
|---|---|---|
| 1 cm | 11 % / 3,3 % | 6 % / 2,1 % |
| 3 cm | 29 % / 8,1 % | 6 % / 2,1 % |
| 5 cm | 145 % / 27 % | 6 % / 2,1 % |

**Dica:** use uma tolerância bem abaixo da altura do para-choque (ex.: 0,3 m), desde que a leitura do asfalto não oscile tanto; o atraso da foto precisa ser de pelo menos ~300 ms para dar tempo do carro passar pelos dois feixes (900 ms é o padrão).
