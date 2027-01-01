# Plataforma Robótica Diferencial 2WD — ESP32 (Versão 6)

Este repositório contém o firmware embarcado, as ferramentas de diagnóstico, monitoramento sem fio e a documentação de engenharia para um robô móvel de tração diferencial (2WD) baseado no microcontrolador **ESP32-D0WD-V3**.

O sistema executa com extrema repetibilidade e controle em malha fechada trajetórias formadas por segmentos de reta (mm) e pivô (graus) orientados por IMU — com o quadrado fechado de 500 mm por lado e pivôs de 90° como missão padrão —, agora com **telemetria bidirecional em tempo real via Wi-Fi/WebSocket**, **dashboard web embarcado** e **ponte ESP-NOW para ESP32**.

---

> [!IMPORTANT]
> **Versão ativa: `firmware_robo2wd_v6/` (em desenvolvimento, baseada na V5 homologada)**
> A V5 homologada foi preservada em [`legacy/firmware_robo2wd_v5/`](legacy/firmware_robo2wd_v5/) e a V4 funcional em [`legacy/firmware_robo2wd_v4/`](legacy/firmware_robo2wd_v4/). Mudanças futuras devem ocorrer apenas na pasta V6; o comportamento padrão (quadrado) permanece idêntico ao validado na V5.
> As implementações anteriores (V1 por software, V2 bloqueante e V3 com fio/serial) foram preservadas na pasta [`legacy/`](legacy/) para histórico de engenharia.

---

## 🚀 Base funcional herdada da Versão 4

* **Conectividade Sem Fio e Telemetria em Tempo Real:**
  * **Wi-Fi Station & WebSocket Server (telemetria adaptativa: 20 Hz em movimento / 2 Hz parado):** Transmissão contínua de telemetria completa (RPM alvo/real, pulsos de encoders, ângulo de Yaw da IMU, comandos PWM e estados da FSM).
  * **Dashboard Web Embarcado (PROGMEM):** Acessível diretamente pelo navegador via `http://robo.local/` ou pelo IP local, com gráficos em tempo real (Chart.js), visualização de estado, disparo remoto de trajetória e exportação direta para CSV.
  * **Ponte ESP-NOW (gateway ESP32):** Firmware dedicado em `gateway_espnow/` para operação transparente via rádio 2.4 GHz em campo ou bancada sem necessidade de roteador Wi-Fi.
  * **Monitor e Logger Python:** Utilitário assíncrono em `robo_monitor/` para gravação e análise automatizada de corridas.
* **Fusão Sensorial e Orientação Absoluta (IMU Bosch BMI160):**
  * Correção giroscópica contínua em retas (`IMU_KP_YAW_RETA = 2.0`) reduzindo o desvio angular para menos de 1°.
  * Parada de pivô por delta de Yaw com **antecipação calibrada**: `PIVO_ANTECIPACAO_GRAUS = 5.7°`, `VELOCIDADE_GIRO_RPM = 20` e piso de rampa exclusivo `VELOCIDADE_MIN_PIVO_RPM = 12`. O corte ocorre em ~85° e a **inércia de frenagem** (~5°) completa os ~90° — sem derrapagem nem overshoot.
  * **Antecipação da reta** (`RETA_ANTECIPACAO_MM = 20`): o alvo de ticks é 480 mm (em vez de 500) para compensar os ~20 mm de deslizamento pós-corte. A rampa de desaceleração usa o mesmo alvo antecipado, então o robô já chega ao corte devagar — o que também reduziu a inércia dos pivôs seguintes. Resultado em solo: lados de ~500 mm e quadrado fechando em 3–18 mm.
* **Diagnóstico de Rumo e Odometria:**
  * Rumo por odometria (`g_yawOdom`), divergência IMU × encoders (`diverg`) e **autoteste de bias do giroscópio no boot**.
  * Telemetria com `yawReal` (corte + inércia), `inercia` e `inerciaOdom`.
  * Comandos de bancada no dashboard: `📏 Reta 500` e `🔄 Pivô 90`.
* **Compensação Dinâmica de Zona Morta e Atrito:**
  * Feedforward proporcional à velocidade (curva PWM×RPM medida em bancada, corrigida por `CURVA_FATOR_CARGA = 0.80`), eliminando tempo de estol na partida e entregando pulso adequado em qualquer velocidade alvo.
* **Periféricos Nativos de Silício (ESP-IDF):**
  * **MCPWM (Motor Control PWM):** Timer de 1 MHz dedicado gerando pulsos para ESC a 50 Hz com resolução de $1\,\mu\text{s}$.
  * **PCNT (Pulse Counter):** Decodificação por hardware de quadratura 4x com filtro digital de 1000 ns, desonerando 100% da CPU.
* **Máquina de Estados Não-Bloqueante (FSM):**
  * Loop orientado a tempo (`millis()`) com Task Watchdog Timer por hardware ativo (5s).

---

## 📁 Estrutura de Diretórios

```
Teste_car_0/
├── firmware_robo2wd_v6/       # [ATIVA] Desenvolvimento da Versão 6
│   ├── config.h               # Cinemática, ganhos, limites, Wi-Fi e portas de rede
│   ├── secrets.h              # Credenciais de rede local (ignorado pelo git)
│   ├── wifi_telemetry.h       # Driver Wi-Fi, servidor WebSocket e Dashboard HTML PROGMEM
│   ├── fila_comandos.h        # Fila única de comandos remotos (WS + ESP-NOW), STOP prioritário
│   ├── missao.h               # Modelo, parser e validação das missões parametrizáveis (1..16 segmentos)
│   ├── motor_control_mcpwm.h  # Driver MCPWM (1 MHz, 50 Hz, 1 us)
│   ├── encoder_reader_pcnt.h  # Driver PCNT (Quadratura 4x + Filtro EMA)
│   ├── imu_bmi160.h           # Driver I2C nativo para IMU Bosch BMI160
│   ├── pid_controller.h       # PID com feedforward por velocidade e Anti-Windup
│   ├── telemetry_recorder.h   # Gravador de telemetria em RAM (dump serial/WebSocket)
│   └── firmware_robo2wd_v6.ino# Firmware V6 (FSM sobre missões; default = quadrado da V5)
├── gateway_espnow/            # [GATEWAY] Firmware do gateway ESP32 (Ponte ESP-NOW <-> USB)
│   └── gateway_espnow.ino
├── robo_monitor/              # [FERRAMENTAS PC] Scripts de recepção e análise de dados
│   ├── robo_ws_logger.py      # Logger WebSocket assíncrono para terminal e CSV (+ --replay)
│   ├── capturar_dump.py       # Captura o dump do gravador em RAM via serial
│   ├── capturar_dump_wifi.py  # Captura o dump do gravador em RAM via WebSocket
│   ├── gateway_espnow.py      # Ponte serial do gateway ESP32 (ESP-NOW <-> PC)
│   ├── requirements.txt       # Dependências Python (websockets, rich, pyserial)
│   └── logs/                  # Diretório de armazenamento de corridas em CSV
├── legacy/                    # [LEGADO] Versões históricas preservadas
│   ├── firmware_robo2wd/      # Versão 1: LEDC + Interrupções de software (ISRs)
│   ├── firmware_robo2wd_v2/   # Versão 2: MCPWM + PCNT em loops bloqueantes
│   ├── firmware_robo2wd_v3/   # Versão 3: FSM + Perfil Trapezoidal + IMU (com fio/serial)
│   ├── firmware_robo2wd_v4/   # Versão 4: baseline funcional com Wi-Fi/dashboard
│   └── firmware_robo2wd_v5/   # Versão 5 homologada (última baseline de solo)
├── diagnosticos/              # Utilitários de diagnóstico e calibração em bancada
│   ├── diag_pcnt/             # Diagnóstico e calibração de encoders em hardware
│   ├── diag_i2c_bmi160/       # Diagnóstico I2C e leitura da IMU BMI160
│   ├── calib_imu_polaridade/  # Validação da polaridade do eixo Z da IMU
│   ├── diag_motor_curve/      # Curva PWM x RPM dos motores
│   └── diag_encoders/         # [LEGADO V1] Teste de encoders (pinout GPIO 23/22)
└── docs/                      # Documentação técnica e de engenharia
    ├── FSD.md                 # Especificação funcional herdada da V4 (v4.0.0)
    ├── INICIO_V6.md           # Estado inicial e critérios de referência da V6
    ├── INICIO_V5.md           # Estado histórico da V5 homologada
    ├── MANUAL_TECNICO.md      # Manual completo de pinagem, cinemática, operação e compilação
    ├── ROTEIRO_ESPNOW.md      # Validação da ponte robô <-> gateway ESP32
    ├── REVISAO_ENGENHARIA.md  # Auditoria de código × doc e plano de melhorias
    └── DIARIO_ENGENHARIA.md   # Registro cronológico detalhado da evolução do projeto
```

---

## 📌 Mapeamento de Pinos (GPIO)

| Pino ESP32 | Periférico | Função Física |
| :---: | :---: | :--- |
| **GPIO 19** | MCPWM Op1 | Sinal do ESC Motor Esquerdo (Canal 1) |
| **GPIO 18** | MCPWM Op2 | Sinal do ESC Motor Direito (Canal 2) |
| **GPIO 16** | PCNT Unit0 | Fase A do Encoder Esquerdo (mesmo lado da placa) |
| **GPIO 17** | PCNT Unit0 | Fase B do Encoder Esquerdo (mesmo lado da placa) |
| **GPIO 33** | PCNT Unit1 | Fase A do Encoder Direito |
| **GPIO 32** | PCNT Unit1 | Fase B do Encoder Direito |
| **GPIO 21** | I2C SDA | **USADO** – SDA da IMU BMI160 |
| **GPIO 22** | I2C SCL | **USADO** – SCL da IMU BMI160 |
| **GPIO 23** | GPIO | **LIVRE** para uso geral / interrupção |

---

## 📖 Documentação Completa

* 📄 **[Estado inicial da V6](docs/INICIO_V6.md)**
* 📄 **[Estado histórico da V5](docs/INICIO_V5.md)**
* 📄 **[Plano das missões parametrizáveis](docs/PLANO_ITEM_5_MISSOES_PARAMETRIZAVEIS.md)**
* 📄 **[Plano e estado do novo monitor de telemetria](docs/PLANO_MONITOR.md)**
* 📄 **[Manual Técnico e de Operação](docs/MANUAL_TECNICO.md)**
* 📄 **[Especificação Funcional da V4 (histórica)](docs/FSD.md)**
* 📄 **[Roteiro de Validação do Enlace ESP-NOW](docs/ROTEIRO_ESPNOW.md)**
* 📄 **[Diário de Engenharia](docs/DIARIO_ENGENHARIA.md)**
* 📄 **[Revisão de Engenharia da V4](docs/REVISAO_ENGENHARIA.md)**

## Atualizações Recentes (01/01/2027 — dashboard V6 reestruturado)

- **Dois mapas lado a lado:** trajeto predefinido (seletor com Quadrado 500, Retângulo 500×300, Triângulo equilátero 500, Losango e Ida e volta 500) e missão do usuário por waypoints clicáveis (−500…+500 mm, robô no centro). O mapa inativo fica apagado; rastro e robô só aparecem no mapa em uso.
- **Novos comandos na barra superior:** START predefinido, START missão do usuário e um único STOP; diagnósticos e download/dump mantidos. Envio de missão aguarda os ACKs antes de `missao_run`; o quadrado padrão usa `missao_default` + `missao_run` (mantém `FECHAR_360`).
- **Editor sincronizado:** texto `R/P` ↔ waypoints, pivô final opcional, fechar no início e importação de arquivo `.txt` pelo navegador. Dados de diagnóstico/posição foram para um card próprio abaixo dos mapas.
- **Verificação:** 48 testes Python verdes (sem skips), 6 suítes nativas verdes e compilação no core `esp32:esp32@3.1.2` com **1.195.208 B de flash (91%)** e **124.496 B de RAM (37%)**. Firmware gravado na COM4 em 01/01/2027 (boot verificado) e testado pelo operador no campo com resultado positivo. Detalhes em [`docs/PLANO_MONITOR.md`](docs/PLANO_MONITOR.md) e [`docs/INICIO_V6.md`](docs/INICIO_V6.md).

## Atualizações Recentes (31/12/2026 — V6: missões parametrizáveis, item 5)

### Firmware
- **Missões parametrizáveis (`missao.h`):** 1 a 16 segmentos atômicos de reta (`R <mm> [sentido]`, 50–2000 mm) ou pivô (`P <graus> [sentido]`, 1–360°), com sentido `+1`/`-1` e validação estrita; parser, serialização e testes nativos próprios (`tests/native/test_missao.cpp`).
- **Missão padrão idêntica à V5:** 8 segmentos (4 × reta 500 mm + pivô 90° anti-horário), com flag interna `FECHAR_360` apenas no último pivô; missões arbitrárias não fecham 360° automaticamente.
- **Comandos remotos:** `missao_default`, `missao_limpar`, `missao_add <r|p> <valor> [sentido]`, `missao_run` e `missao_get` (JSON paginado em até 3 segmentos por linha, via fila de dump), aceitos por WebSocket e ESP-NOW e reconhecidos pelo gateway. ACKs curtos (`ACK:<cmd>:ok|erro:<motivo>`) retornam pelo canal de origem.
- **FSM generalizada:** executa qualquer missão (inclusive início por pivô ou segmentos consecutivos do mesmo tipo); os diagnósticos `reta`/`retare`/`pivo`/`pivo360`/`pivo360r` usam uma execução temporária de 1 segmento sem alterar a missão ativa/rascunho.
- **Contratos atualizados:** `sd` é o índice sequencial do segmento (`1..N`, `of=N`); `REC_SEG_MAX = 16`; `CMD_FILA_MAX = 18` (comporta `missao_limpar` + 16 `missao_add` + `missao_run` em rajada); `CMD_PARAM_MAX = 20`.
- **Dashboard:** editor de missão (uma linha por segmento), botões Enviar/Executar/Ler/Padrão, parser JS testado, `missao_get` paginado e mapa ideal gerado a partir da missão ativa (para o quadrado padrão, os vértices e a janela do mapa são os mesmos de antes).
- **DRAM:** para caber em `.dram0.bss` no core `esp32:esp32@3.1.2`, `MissaoSeg` foi compactada para 8 B, a execução usa estado de diagnóstico mínimo em vez de uma terceira missão, e `REC_MAX_SAMPLES` passou de 1660 para 1640 (20 × 44 B = 880 B; ~82 s a 20 Hz).

### Compilação e testes (31/12/2026)
- Core obrigatório `esp32:esp32@3.1.2`: **1.176.712 B de flash (89%)** e **124.496 B de RAM global (37%)**; sem gravação nem teste de movimento nesta etapa.
- **6 suítes nativas** (`test_cinematica`, `test_pivo`, `test_recorder`, `test_fusao`, `test_fila_comandos`, `test_missao`) e **42 testes Python** verdes (sem skips; os testes de dashboard usam o Node embarcado do Hermes quando o `node` do PATH é um shim).

## Atualizações Recentes (30/12/2026 — item 9: telemetria e comandos)

### Firmware
- **Fila única de comandos (`fila_comandos.h`):** WebSocket e ESP-NOW compartilham a mesma fila FIFO; `stop` tem flag prioritária que limpa comandos pendentes anteriores, e o `loop()` é o único consumidor. Removidos os slots únicos `_newCommand`/`_lastCmd` e `sendRaw`.
- **Dump remoto fora do `loop()`:** o laço apenas enfileira linhas; a tarefa de rede transmite via WebSocket ou ESP-NOW (hook), sem concorrência de socket. `start`/`reta`/`pivo`/`reset`/`dump` são recusados durante um dump ativo.
- **Limites e diagnóstico:** `MAX_WS_CLIENTS = 3`, contadores de telemetria descartada, JSON truncado, recusas de dump, pico de fila, clientes WS recusados e pico de pilha da tarefa, publicados a cada 60 s no Serial (`[NET]`).

### Validação em bancada (30/12/2026, sem cabo, via WebSocket)
- Firmware gravado pela COM4 (1.164.416 B de flash / 124.552 B de RAM, core 3.1.2); boot OK (IMU, Wi-Fi `192.168.0.103`, HTTP/WS).
- Limite de 3 clientes WS, rajada `start`+`stop`, dump completo (413 `REC` + 8 `SEG`), recusas durante o dump e retomada confirmados.
- **Quadrado completo:** `CONCLUIDO` em 21,65 s, retas `499,2–500,5 mm`, pivôs `89,4°–91,1°`, `yawReal = 350,8°` (erro −9,2°), divergência final −22,6°, fechamento estimado ~54,5 mm. Logs em `robo_monitor/logs/quadrado_20261230_181204/`.
- **ESP-NOW validado (gateway na COM5):** telemetria JSON agora nunca trunca (formato completo com fallback ≤ 249 B), `WIFI_PS_NONE` no robô e gateway com unicast + ACK/retentativas e busca automática de canais 1–13; 5/5 ciclos `start`/`stop`, CSV com 17 colunas, dump via ESP-NOW salvo em `<csv>_dump.txt` e replay conferido.
- **Quadrado completo via ESP-NOW (30/12/2026):** `CONCLUIDO` em 20,98 s, retas 499,3–500,6 mm, pivôs 90,2°–90,8°, `yawReal = 353,18°` (erro −6,82°), fechamento 53,7–77,3 mm; dump 388 `REC` + 8 `SEG` em 42,07 s com replay OK; logs em `robo_monitor/logs/quadrado_espnow_20261230_185354/`.
- **Testes:** 5 suítes nativas e 38 testes Python (1 skip), todos verdes.

## 📄 Atualizações Recentes (27/11/2026 — frenagem ativa)

### Firmware
- **Frenagem ativa no corte (`SUB_FRENAGEM`):** ao atingir a meta, em vez de ir direto ao neutro, o firmware aplica um pulso curto **oposto ao movimento de cada roda** e só então vai ao neutro e entra na pausa. Constantes: `FRENAGEM_ATIVA = true`, `FRENAGEM_PWM_US = 1400`, `FRENAGEM_TEMPO_MS = 60`. A inércia é integrada durante a frenagem, então o rumo real do mapa continua correto.
- **Frenagem espelhada no pivô:** na reta as duas rodas frenam com ré (1400/1400); no pivô uma freia com ré e a outra com frente (1400/1600, espelhado em torno do neutro). Aplicar 1400 nas duas acelerava a roda que já vinha em ré e fazia o giro **aumentar** ~2° em vez de parar.
- **`PIVO_ANTECIPACAO_GRAUS` 5,7° → 3,7°:** com frenagem o corte por IMU passou a acontecer em ~86° e o salto de yaw pós-corte caiu de ~2° para ~0,3°. A antecipação menor compensa parte do giro adicional do pulso.
- **Dashboard — gráficos não acumulam tempo ocioso:** só `RETA`/`PIVO` alimentam os gráficos; telemetria de `CONCLUIDO`/`AGUARDO` (2 Hz com o robô parado) é descartada, e cada nova execução limpa o histórico e zera o relógio (eixo relativo ao início do movimento). Antes a série sumia para a esquerda após períodos sem operação.

### Resultados no solo (bateria 7,8–8,5 V)
| Configuração | Lados | Pivôs | Fechamento |
| :--- | :--- | :--- | :--- |
| Sem frenagem (5,7°) | 499,6 mm | ~90,5° | 8–18 mm |
| Frenagem igual, pulso 120 ms | 497 mm | 94,0° | 104 mm |
| Frenagem espelhada, 120 ms | 499,2 mm | 92,3° | 60 mm |
| Espelhada, 3,7°, 120 ms | 496,5 mm | 92,7° | 72 mm |
| **Espelhada, 3,7°, 60 ms (vigente)** | **499,2 mm** | **92,2°** | **55,8 mm** |

- A frenagem reduziu o deslizamento longitudinal da reta de ~20 mm para ~3 mm e o salto de yaw no corte de ~2° para ~0,3°.
- Os pivôs ainda fecham em ~92° (resíduo ~2° sistemático, independente de bateria, antecipação ou duração do pulso) — a alavanca para corrigi-lo é a rampa/velocidade do pivô, não a antecipação. Registrado como ponto aberto.
- **Lição operacional:** nunca rodar teste de solo imediatamente após gravar firmware — o robô fica suspenso, o corpo não gira, o pivô cai no fallback de ticks (yaw ~0°) e o teste não valida nada. Um dump assim foi descartado.

### Commits / testes
- `9a9ca19` zoom horizontal nos 3 gráficos; `f4d10cc` gráficos ignoram tempo ocioso (push feito).
- 16 + 17 testes nativos, 20 Python, compilação 1.154.135 bytes (29%) / 121.232 bytes (36%) RAM — todos verdes.
- **15/12/2026:** o gravador do dump passou a gravar `yawReal` (10ª coluna), o replay do `robo_ws_logger.py` e a captura Wi-Fi passaram a usar esse cabeçalho (17 colunas) e aceitam o formato antigo; `test_recorder.cpp` e o teste de replay travam o formato.

## 📄 Atualizações Recentes (27/11/2026)

### Firmware
- **Antecipação da reta (`RETA_ANTECIPACAO_MM = 20`):** `iniciarMovimentoReta()` agora calcula o alvo de ticks com `distanciaMm - 20`, e a rampa trapezoidal usa esse mesmo alvo. O robô corta os motores antes do nominal e desliza ~20 mm até parar — antes parava em 517–522 mm; agora em ~500 mm. Espelha `PIVO_ANTECIPACAO_GRAUS`, mas em distância. O erro não é de odometria: os encoders contam corretamente, é inércia pós-corte.
- **Pivô com inércia menor:** `VELOCIDADE_GIRO_RPM` 25 → **20** e novo `VELOCIDADE_MIN_PIVO_RPM = 12` (piso da rampa do pivô, separado de `VELOCIDADE_MIN_RPM = 20` das retas). Antes, com `GIRO = MIN = 20`, a rampa final ficou plana e o robô não desacelerava antes do corte; com piso 12 a rampa desacelera de 20 para ~15 RPM, reduzindo a inércia de ~8,5° para ~5°. `calcularRPMTrapezoidalCurva()` usa a nova constante; as retas seguem com `VELOCIDADE_MIN_RPM = 20`.
- **`PIVO_ANTECIPACAO_GRAUS` mantido em 5,7°:** o próprio `config.h` documenta que reduzir a antecipação piora (0,7° → giro real ~95°). A alavanca correta era a velocidade/rampa, não a antecipação.

### Resultados no solo
- **Reta isolada:** 517,5/521,6 mm → **499,5/504,2 mm** (erro médio +19,5 mm → +1,9 mm).
- **4 pivôs 90° consecutivos:** inércia ~6,7° → ~5,5°, giro real 91,85° → **90,77°**.
- **Quadrado:** lados de **496,5 mm** e pivôs de **89,75°** (soma 359°) com fechamento de **2,8 mm**; segunda rodada: lados **499,6 mm**, pivôs **90,56°**, fechamento **17,6 mm**. Faixa real de fechamento ~3–18 mm (variação de calibração do giroscópio no boot: bias −0,020 a −0,010 °/s).
- **Efeito colateral positivo:** reduzir o alvo da reta diminui a energia que o robô leva para o pivô seguinte — os pivôs caíram de 91,8° para 89,75° sem mexer na antecipação.

### Testes
- 16 + 17 testes nativos, 18 Python, todos verdes; compilação e upload verificados.

## 📄 Atualizações Recentes (24/11/2026)

### Firmware
- **Rede fora do laço de controle:** a publicação de telemetria (WebSocket e ESP-NOW) passou a rodar em uma tarefa dedicada no core 0; o laço apenas enfileira pacotes, sem esperar o enlace. Essa era a causa da perda de trajetória — a escrita síncrona no socket TCP bloqueava ~1 s quando o peer não drenava, com os motores no último PWM.
- **Diagnóstico de travamento:** a telemetria ganhou `lm` (maior intervalo entre iterações do laço) e `sr`/`si` (pior bloco e qual bloco). Foram esses campos que localizaram a causa.
- **IMU BMI160:** barramento I2C de 400 kHz → **100 kHz** e `Wire.setTimeOut(5)` — o driver usa timeout padrão de 1000 ms por transação, e os motores escovados injetam EMI no barramento.
- **Resultado no solo:** 4 quadrados consecutivos com `lm` de 11–12 ms, fechamento de **6,4–21,4 mm** e erro de rumo de até 2,2°. Um dos testes teve um buraco de 1750 ms na telemetria sem qualquer reflexo na trajetória.
- **Precisão depende da carga da LiPo:** 4 pivôs somaram 360,96° a 8,20 V contra 356,58° a 7,46 V.

### Testes
- 16 + 17 + 9 testes nativos, 18 Python, CI verde.

## 📄 Atualizações Recentes (19/11/2026)

### Firmware
- **Rumo real com inércia:** `yawReal` = `g_yawAbs + g_inerciaTotal` — os cortes **mais** a inércia de frenagem de **todos** os pivôs. O valor anterior congelava no corte e escondia ~5–9° por pivô, e o `yawReal` somava só a inércia do último segmento (~14° errado no fim).
- **Pivô recalibrado em solo:** `VELOCIDADE_GIRO_RPM` 35 → **25 RPM** e `PIVO_ANTECIPACAO_GRAUS` 0,7° → **5,7°**. Pivôs medidos em 88,2–90,7° (média ≈ 89,7°).
- **Diagnóstico de rumo:** `g_yawOdom` (odometria com sinal), `diverg` (IMU × encoders), `gyroBias` com autoteste no boot, e acumuladores separados de inércia (`inercia`, `inerciaOdom`).
- **Comandos de bancada no dashboard:** `📏 Reta 500` (`t`) e `🔄 Pivô 90` (`g`).
- **Wi-Fi:** reconexão automática no `loop()` — antes `g_wifiOk` era setado uma única vez no `setup()` e uma queda deixava o dashboard "Desconectado".
- **Gravador:** 1700 amostras × 40 bytes (85 s) — as colunas de diagnóstico estouraram o DRAM em 1984.

### Resultados no solo
- **Quadrado:** fechamento de **7,8–8,7 mm**, lados de 503–504 mm pelos ticks, erro de direção de **−1,3° a −2,4°**.
- **Mapa do dashboard:** rastro desenhado com o **rumo real**; o quadrado ideal fecha em ~7 mm e o traçado coincide.

### Testes
- 16 + 17 testes nativos, 15 Python (inclui validação de sintaxe do JS do dashboard com `node --check`).

## 📄 Atualizações Recentes (16/11/2026)

### Firmware
- **Feedforward por velocidade:** o PID interpola a curva PWM×RPM medida em bancada (`diag_motor_curve`) e corrige por `CURVA_FATOR_CARGA = 0.80` (carga no solo). Substitui o feedforward fixo de 110 µs; `PID_KI = 1.5`.
- **Pivô calibrado em solo:** antecipação `PIVO_ANTECIPACAO_GRAUS = 0.7°` (corte em 89,3°). Resultado: 90,29° ± 0,54°, contra 89,7–91,0° do ajuste anterior.
- **Gravador de telemetria em RAM** (`telemetry_recorder.h`): 2000 amostras a 20 Hz (100 s), com dump por Serial (`d`) ou WebSocket (`dump`). Permite testar no solo sem cabo serial.
- **Comandos remotos centralizados:** `start`/`stop`/`pause`/`reset`/`dump` em um único ponto do `loop()` — a flag `_newCommand` antes era consumida por blocos concorrentes e descartava comandos.
- **Robustez:** timeout automático de 5 s desativado quando o Wi-Fi está conectado; estado final repetido gravado no máximo 1×/2 s para não descartar o teste do buffer circular.

### Ferramentas PC
- `robo_monitor/capturar_dump_wifi.py` — captura o dump do gravador via WebSocket, com reconexão automática.
- `robo_monitor/capturar_dump.py` — captura via serial.
- `robo_monitor/robo_ws_logger.py --replay dump.txt --saida out.csv` — converte o dump em CSV.
- `diag_motor_curve/` com Wi-Fi: varredura não-bloqueante, buffer em RAM e página web (`sweep`/`csv`/`clear`).
- **ESP-NOW no robô (`espnow_link.h`)**: telemetria JSON a 5 Hz ao gateway ESP32 e recepção dos comandos `start`/`stop`/`pause`/`reset`/`dump`. Compatível com ESP-IDF v4/v5. `robo_monitor/gateway_espnow.py` é a ponte serial do gateway.

## 📄 Atualizações Recentes (13/11/2026)

### Firmware
- **Origem da odometria:** ponto inicial fixado em **(500 mm, 0)**.
- **Ângulos de base específicos por lado:** cálculo de `baseDeg` agora depende do lado da roda, corrigindo a direção esperada.
- **Correção de sinal da seta de orientação:** durante pivôs, a seta agora usa `curHeadingDeg = baseDeg - d.yaw` (antes `+`).
- **Ganho de controle reforçado:** `K_SYNC = 0.15` e `IMU_KP_YAW_RETA = 2.0` para reduzir desvio em retas; pivô com antecipação calibrada (`PIVO_ANTECIPACAO_GRAUS = 0.7°`) e roda calibrada em 66 mm.
- **Clamping de PWM ampliado:** agora ±50 µs (antes ±30 µs).

### Dashboard Web
- **Desenho do quadrado ideal:** agora utiliza as coordenadas reais (500 mm × 500 mm) e segue a sequência **Início → L1 → L2 → L3 → Início**.
- **Rastro de trajetória real:** renderizado em linha verde usando odometria cumulativa, refletindo desvios reais.
- **Indicador de pose:** ponto + vetor direcional com valores de **X, Y (mm)** e **θ (°)** exibidos numericamente.
- **Seta de direção:** orientada corretamente durante pivôs, correspondendo ao movimento real.

Para mais detalhes, veja o [Diário de Engenharia](docs/DIARIO_ENGENHARIA.md).
