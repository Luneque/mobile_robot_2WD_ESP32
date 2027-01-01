# Diário de Engenharia — Projeto Robô Diferencial 2WD com ESP32

---

## Registro Cronológico de Desenvolvimento e Evolução

### 1. Etapa 1: Versão 1 — Abordagem Inicial por Software (Legado: `legacy/firmware_robo2wd/`)
* **Implementação:** PWM gerado pelo periférico LEDC e leitura de encoders via interrupções por software na CPU (`attachInterrupt` em bordas de GPIO).
* **Limitações Observadas:**
  * Alta taxa de transições nos encoders Hall causava sobrecarga contínua de interrupções na CPU, gerando atrasos e perda de bordas de quadratura.
  * O ESC sofria com instabilidade de timing e a odometria acumulava erros acentuados.

---

### 2. Etapa 2: Versão 2 — Migração para Periféricos de Hardware (Legado: `legacy/firmware_robo2wd_v2/`)
* **Implementação:**
  * Substituição do LEDC pelo **MCPWM** do ESP-IDF (timer dedicado de 1 MHz, período de 20 ms / 50 Hz com resolução de $1\,\mu\text{s}$).
  * Substituição das ISRs pelo módulo **PCNT (Pulse Counter)** com decodificação 4x direta em portas lógicas e filtro anti-ruído digital de 1000 ns.
  * Inclusão de compensador de sincronismo cruzado (*cross-coupling*) em linha reta.
* **Calibração Real Homologada:**
  * O teste manual no utilitário de bancada `diag_pcnt` comprovou a redução real de **1:90** e a contagem real de **4.320 pulsos por volta completa** ($12 \text{ PPR} \times 90 \times 4\text{x}$).
* **Limitações Remanescentes:**
  * O código rodava em loops bloqueantes `while(true)` dentro do `setup()`.
  * Ausência de perfil de aceleração (degrau abrupto de velocidade que causava patinagem em velocidades mais altas).
  * Curvas de pivô sem proteção contra travamento de roda (*stall*).

---

### 3. Etapa 3: Versão 3 — Arquitetura Oficial Robusta e Não-Bloqueante (`firmware_robo2wd_v3/`)
Para elevar o projeto ao nível de maturidade industrial, a Versão 3 foi implementada com os seguintes avanços:
1. **Validação Estrita de Hardware:** Se qualquer unidade PCNT ou gerador MCPWM falhar no boot, o robô aborta a operação de forma segura em `ESTADO_FALHA_HARDWARE`, evitando *Kernel Panics*.
2. **Máquina de Estados Não-Bloqueante no `loop()`:** A trajetória do quadrado foi migrada para uma máquina de estados finita (FSM) orientada a tempo (`millis()`), com aguardo real de comando `'s'` na serial ou timeout automático de 5 segundos.
3. **Task Watchdog Timer (TWDT):** Reconfigurado via `esp_task_wdt_reconfigure()` para 3 segundos e subscrito apenas após o armamento do ESC, protegendo o robô contra *deadlocks* sem risco de reinicialização prematura no boot.
4. **Proteção Contra Roda Travada (*Stall*):** Checagem ativa de desbalanceamento ($|\,|rpm_1| - |rpm_2|\,| > 45\%$) agora presente tanto em retas quanto em giros pivô, desligando os motores imediatamente em `ESTADO_EMERGENCIA`.
5. **Perfil Trapezoidal de Velocidade e Otimização para 80 RPM:**
   * Aceleração calibrada em 50 mm ($\approx 600\text{ mm/s}^2$) e desaceleração em 60 mm.
   * O robô atinge velocidade de cruzeiro de **80 RPM ($\approx 293\text{ mm/s}$)** mantida durante 78% do segmento, reduzindo o tempo de reta para **$\approx 1,88\text{ s}$** com parada milimétrica sem deslizamento.
   * Giros de 90° otimizados para **50 RPM** ($\approx 0,52\text{ s}$).

---

### 4. Etapa 4: Integração da IMU Bosch BMI160 (10/11/2026 — commit `032dc0e`)
* **Motivação:** Movimentos em linha reta apresentavam desvio acumulativo que a sincronização por encoder não conseguia compensar completamente. As curvas de pivô dependiam exclusivamente de tempo morto estimado.
* **Remapeamento de Hardware:**
  * Encoder esquerdo migrado de GPIO 23/22 → **GPIO 16/17**, liberando o barramento I2C (GPIO 21/22) para a IMU.
* **Driver `imu_bmi160.h` criado:**
  * Comunicação I2C nativa a 400 kHz (sem biblioteca externa).
  * Inicialização do giroscópio (modo normal, ODR 100 Hz, faixa ±250°/s) e do acelerômetro (modo normal, ODR 100 Hz, faixa ±2g).
  * Calibração estática de *bias* do giroscópio (`calibrateGyro()`) com média de 150 amostras em repouso.
  * Integração de ângulo de guinada (Yaw) via `update(float dt_sec)` com `dt` em segundos.
  * Funções `resetYaw()` e `getYawAngleDeg()` para uso pela FSM.
* **Integração no firmware V3:**
  * Correção de rumo em retas via `IMU_KP_YAW_RETA` (ganho proporcional sobre o erro de Yaw).
  * Critério de parada de curva substituído de temporizador por limiar de Yaw integrado.

---

### 5. Etapa 5: Calibração de Polaridade do Eixo Z (10/11/2026 — commit `969d368`)
* **Problema:** Sem calibração de polaridade, a correção de rumo operava na direção errada — amplificando o desvio em vez de corrigi-lo.
* **Procedimento:** Utilitário `calib_imu_polaridade/calib_imu_polaridade.ino` executado com giro manual no sentido horário.
  * Resultado: Eixo Z bruto reportava valor **NEGATIVO** para giro horário (convenção oposta ao esperado).
* **Correção aplicada:** Leitura invertida `-readRawGyroZ()` no driver (tanto em `calibrateGyro()` quanto em `update()`), estabelecendo a convenção: **giro horário = Yaw positivo**.
* **Ajuste de ganho:** `IMU_KP_YAW_RETA` reduzido de `1.2f` → `0.6f` para evitar oscilação no controle de rumo (sobreposição com sincronismo de encoders).

---

### 6. Etapa 6: Correções Lógicas de `yawError` e `IMU_KP_PIVO` (11/11/2026 — commit `bc36eef`)
* **Problema raiz identificado:** A instrução `float yawAtual = abs(imu.getYawAngleDeg())` descartava o sinal do ângulo, provocando:
  1. **Retas:** A correção de rumo era aplicada na direção **errada** (sempre "corrigia" como se o robô estivesse desviando para a mesma direção, independentemente do desvio real).
  2. **Curvas:** O progresso do pivô era subestimado (ângulo absoluto ≠ ângulo relativo ao início da curva), fazendo o robô girar além ou aquém dos 90°.
* **Solução — erro relativo com sinal preservado:**
  * `imu.resetYaw()` é chamado no início de cada segmento (reta ou curva) e zera o ângulo de yaw.
  * O erro relativo é o próprio yaw medido: `float yawError = yawAtual;` (preserva o sinal, pois o reset garante a referência zero).
  * A variável intermediária `g_yawRef` foi removida por ser redundante (o `resetYaw()` já zera o ângulo).
* **`IMU_KP_PIVO` (removido na Etapa 7):** Tinha sido aplicado como `sync_corr += yawError * IMU_KP_PIVO;`, mas o termo era redundante e causava translação no pivô — ver Etapa 7.
* **Critério de parada de curva atualizado:** `yawAbs >= (g_anguloTotalGraus - 2.0f)` — tolerância de 2° previne loop infinito por latência de leitura.
* **Acelerômetro:** Configurado pelo driver (ODR 100 Hz, ±2 g), mas não lido pelo firmware — apenas o utilitário `diag_i2c_bmi160` faz a leitura. Dados disponíveis para fusão sensorial futura.
* **Compilação:** ✅ 317.328 bytes (24% flash), 23.756 bytes RAM. Gravado em COM9.

---

### 7. Etapa 7: Remoção da correção de yaw no pivô (11/11/2026)
* **Problema:** O termo `sync_corr += yawError * IMU_KP_PIVO` era aplicado em modo comum (o mesmo sinal nos dois motores). Em um pivô, isso não altera a taxa de rotação (a diferença entre as rodas permanece) e causa uma translação proporcional ao yaw — o robô derivava durante a curva.
* **Correção:** Termo removido e `IMU_KP_PIVO` eliminado de `config.h`. A IMU continua atuando no pivô pelo critério de parada (`|yawError| ≥ (ânguloAlvo − 2°)`) e pelo mapeamento do perfil trapezoidal.

---

### 8. Etapa 8: Versão 4 — Conectividade Sem Fio, Dashboard Web e Otimização Dinâmica (12/11/2026 — commits `e6c03f0`, `9e2682d`)
* **Motivação:** A dependência do cabo serial USB limitava testes com o robô em solo livre e impedia análise gráfica contínua de variáveis de controle (RPM, Yaw, PWM e Ticks).
* **Desenvolvimento da Versão 4 (`firmware_robo2wd_v4/`):**
  * **Driver `wifi_telemetry.h`:** Integração do rádio Wi-Fi (modo Station na rede local) com servidor HTTP (porta 80), mDNS (`http://robo.local/`) e servidor WebSocket assíncrono (porta 81).
  * **Dashboard Web Embarcado:** Interface HTML/JS com dark theme em memória flash (PROGMEM), renderizando gráficos em tempo real com Chart.js (janela de 15s), botões de comando remoto (**START**) e exportação instantânea de dados em CSV.
  * **Partida Remota Segura:** O robô pode ser disparado remotamente pelo navegador via WebSocket sem cabo de dados conectado.
  * **Ponte ESP-NOW (`gateway_espnow/`):** Firmware dedicado para um microcontrolador ESP32 auxiliar permitir telemetria transparente via rádio 2.4 GHz em campo aberto sem roteador Wi-Fi.
  * **Ferramenta PC (`robo_monitor/`):** Script `robo_ws_logger.py` para monitoramento no terminal via biblioteca `rich` e salvamento automático de logs em CSV.
* **Calibração Dinâmica Pós-Telemetria em Solo:**
  * **Problema diagnosticado no CSV 1:** O robô ficava ~3,0 s parado no início de cada reta vencendo atrito estático com o feedforward original de 50 µs (`ESC_DEADBAND_US`).
  * **Ajuste aplicado:** Feedforward de zona morta elevado para `110.0 µs` (`ESC_DEADBAND_US`), rompendo o atrito estático no ciclo zero (t=0) e reduzindo o tempo de reta de ~7,6 s para ~3,8 s.
  * **Controle Angular Reforçado:** Ganho proporcional de Yaw em retas aumentado de `0.6` para `1.2` (`IMU_KP_YAW_RETA`) e sincronismo de encoders aumentado para `0.08` (`K_SYNC`), reduzindo o desvio angular para menos de 2°.
* **Resultados Homologados:** O robô executou o quadrado completo de 4 lados e 4 curvas com arrancada imediata, fechamento perfeito do percurso e telemetria 100% gravada sem perdas.

---

### 9. Etapa 9: Refinamento Físico de Polaridade, Fechamento de Pivô a 90° e Cruzeiro (12/11/2026 — commits `4b24c2e`, `77339d5`)
* **Correção Crítica da Polaridade de Yaw (`imu_bmi160.h`):**
  * Verificou-se que a inversão manual `-readRawGyroZ()` gerava sinal negativo para giro à direita (horário), gerando realimentação positiva em retas.
  * Restaurada a leitura direta `readRawGyroZ()`, restabelecendo a convenção: **giro horário = Yaw positivo (+)** e realimentação negativa estável.
* **Calibração da Tolerância de Pivô para 90,0° Real:**
  * O critério de corte foi ajustado de 88,0° para **89,0°** (`yawAbs >= (g_anguloTotalGraus - 1.0f)`).
  * Com a desaceleração inercial durante a pausa de 800 ms, o robô passou a parar cravado em **+89,1° a +90,2°** (erro médio < 0,55° por curva).
* **Calibração Realista do Cruzeiro (55 RPM):**
  * Redefinido `VELOCIDADE_CRUZEIRO_RPM` de 80 RPM para **55 RPM (~201 mm/s)**, alinhado à curva de torque/tensão da bateria 2S e caixa 1:90 em retas de 500 mm.
  * O erro de velocidade em regime foi zerado e a diferença residual entre as rodas caiu para menos de 90 ticks (< 4 mm).
* **Parada Remota via WebSocket:** Implementado tratamento para comandos de parada imediata (`stop` / `pause`).
* **Padronização JSON Numérico:** Os campos `yaw`, `r1`, `r2` e `rt` foram convertidos para tipos numéricos puros no payload JSON do WebSocket.

---

### 10. Etapa 10: Recalibração Cinemática (66 mm), Blindagem de Pivô e Mapa 2D de Trajetória (13/11/2026)
* **Constatação Física:** O par de rodas instalado no chassi possui bitola/diâmetro real de **66,0 mm** (e não 70,0 mm da especificação original).
* **Impacto Odométrico e Cinemático:**
  * Circunferência real recalculada: $C = \pi \times 66,0 = \mathbf{207,345\text{ mm}}$ (antes era $219,911\text{ mm}$).
  * Resolução linear recalculada: $\text{MM\_POR\_PULSO} = \frac{207,345}{4320} \approx \mathbf{0,047997\text{ mm/pulso}}$ (antes era $0,050905\text{ mm/pulso}$).
  * Meta de ticks para reta de 500 mm: $\frac{500}{0,047997} \approx \mathbf{10.417\text{ pulsos}}$ (antes parava em 9.822 pulsos, percorrendo apenas ~471 mm e ficando curto).
  * Meta de ticks de arco por roda no pivô de 90°: $\frac{\pi \times 120 / 4}{0,047997} \approx \mathbf{1.964\text{ pulsos}}$ (antes calculava 1.851 pulsos).
* **Mitigação do Overshoot e Guarda de Movimento no Pivô:**
  * Redução da velocidade alvo do pivô de 50 RPM para **35 RPM** (`VELOCIDADE_GIRO_RPM = 35.0f`), diminuindo a energia cinética e a inércia rotacional no corte de potência a 89,5°.
  * **Guarda Mínima de 200 ticks (`MIN_TICKS_PIVO`):** Elimina condição de corrida na qual o giroscópio ainda carregava yaw residual da pausa anterior e disparava término prematuro a 0° de rotação real. Homologação subsequente registrou **12 pivôs consecutivos sem falhas (média de ~89,9°)**.
* **Compensação de Drift M2 > M1:**
  * Ajuste de `K_SYNC` de 0.08 para **0.15** (+87%), reduzindo a assimetria sistemática do motor direito de ~102 ticks para 86 ticks e estabilizando o desvio de rumo em retas para **0,59° médio**.
* **Visualizador 2D de Trajetória no Dashboard (`wifi_telemetry.h`):**
  * Implementação de elemento Canvas HTML5 de alta fidelidade desenhando o percurso ideal do quadrado (500×500 mm) em linha tracejada azul.
  * Reconstrução contínua da trajetória (*dead reckoning*) plotada em linha verde com base no odômetro calibrado e yaw relativo.
  * Indicador de pose do robô (ponto de localização + vetor direcional) com exibição numérica das coordenadas $(X, Y)$ em mm e ângulo $\theta$ em graus, além de botão para reset da visualização.

---

### 11. Etapa 11: Correção de Rotação por Delta Real ($\Delta\text{yaw}$) e Odometria Cumulativa (13/11/2026)
* **Diagnóstico de Desvio Cumulativo:**
  * O robô acumulava desvio que se agravava a cada volta porque o critério de corte de pivô avaliava o valor absoluto do yaw em vez do delta de rotação efetivo ($\Delta\text{yaw} = \text{yawAtual} - \text{yawStartSeg}$). Qualquer resíduo de yaw (+1° ou +2°) antecipava o corte da curva, fazendo o robô girar apenas ~86° a 88° reais por canto.
  * No painel web, o mapa de trajetória forçava os ângulos nominais de 90° em cada lado (`baseDeg`), mascarando o erro real e desenhando um quadrado ilusório na tela.
* **Correções Aplicadas:**
  1. **Controle por $\Delta\text{yaw}$ no Firmware (`firmware_robo2wd_v4.ino`):** Captura `g_yawStartSeg` no início exato de cada pivô e avalia `fabsf(yawAtual - g_yawStartSeg) >= 89.5°`, garantindo o giro completo e exato de 90° físicos em todas as curvas.
  2. **Odometria Realista e Cumulativa no Dashboard (`wifi_telemetry.h`):** O rastro do mapa agora utiliza orientação global cumulativa contínua, sem forçar múltiplos fixos de 90°. Se houver qualquer imperfeição na pista, o mapa refletirá com exatidão a inclinação e a trajetória real do robô.

---

### 12. Etapa 12: Feedforward por Velocidade, Gravador em RAM e Calibração no Solo (16/11/2026)

* **Diagnóstico da Velocidade (curva PWM × RPM):**
  * O motor não atingia os 55 RPM de cruzeiro, e o feedforward era um valor fixo de 110 µs — eficaz para romper o atrito estático, mas sem relação com a velocidade alvo.
  * O utilitário `diag_motor_curve` levantou a curva real (robô suspenso). Duas medições divergiram bastante entre si (a primeira indicava ~90 RPM em 1850 µs; a segunda, ~116 RPM). A segunda foi adotada por ter sido obtida com o robô em condição estável.
  * Conclusão: o hardware não era o limite. O motor entrega folga acima do alvo; o que faltava era o controle acertar o pulso.

* **Feedforward Proporcional à Velocidade (`pid_controller.h`):**
  * O PID passou a interpolar a curva PWM × RPM e corrigir por `CURVA_FATOR_CARGA` (a curva é medida sem carga; no solo o motor perde ~24% da velocidade).
  * Evolução do fator: `0,75` → `0,80`, calibrado em solo contra o RPM real medido.
  * `PID_KI` subiu de `0,6` para `1,5` quando se constatou que o teto do PID (1500 + 110 + 1,5·200 = 1730 µs) ficava abaixo dos ~1740 µs necessários sob carga.

* **Calibração do Pivô (critério de corte):**
  * O yaw registrado na telemetria **congela no instante do corte** (não inclui frenagem), o que permitiu calibrar a antecipação por comparação direta.
  * A antecipação migrou de um literal `0,5f` para a macro `PIVO_ANTECIPACAO_GRAUS`, calibrada em `0,7°` (corte em 89,3°).
  * Resultado em solo: **90,29° ± 0,54°** (amplitude 1,54°), contra 89,7–91,0° do ajuste anterior. Viés residual de +0,29°.

* **Gravador de Telemetria em RAM (`telemetry_recorder.h`):**
  * Como o robô não pode ficar com o cabo serial conectado durante o teste no solo, a telemetria passou a ser gravada em RAM (2000 amostras a 20 Hz, 100 s) e despejada depois por Serial (`d`) ou WebSocket (`dump`).
  * Armadilhas encontradas: o buffer circular enchia de amostras repetidas de `CONCLUIDO` e descartava o teste (limitado a 1 amostra/2 s); o comando `dump` não ativava a flag `_newCommand`; o timeout automático de 5 s disparava com o Wi-Fi conectado e sobrescrevia o buffer (desativado quando há Wi-Fi).

* **Correção de Concorrência nos Comandos Remotos:**
  * A flag `_newCommand` era consumida por três blocos diferentes do `loop()`. O primeiro a rodar zerava a flag e os demais nunca viam o comando — o `start` remoto parecia ignorado.
  * Solução: tratamento centralizado em um único ponto, com `switch` para `start`/`stop`/`pause`/`reset`/`dump`.

* **Teste no Solo (resultados):**

  | Métrica | Antes | Depois |
  | :--- | :---: | :---: |
  | Pico de RPM nas retas | 70,1 | 58,4 |
  | PWM máximo | 1770 µs | 1744 µs |
  | Tempo por reta | 3,45 s | 3,75 s |
  | Yaw médio do pivô | +90,33° | +90,29° |
  | Desvio padrão do pivô | 0,75° | 0,54° |
  | Amplitude do pivô | 1,35° | 1,54° |
  | Yaw final das retas | até +1,75° | −0,70° a +0,26° |
  | Ticks por reta (alvo 10.417) | 10.443–10.488 | 10.446–10.516 |

  * Nota de método: um primeiro teste com antecipação de 0,7° foi descartado porque o robô ainda não estava posicionado no solo; a repetição confirmou os números acima.

* **Lição registrada:** a velocidade final (~58 RPM contra o alvo de 55) tem importância secundária. O que determina o fechamento da trajetória é a precisão angular dos pivôs (erro sistemático acumula; erro aleatório se dispersa) e a estabilidade de rumo nas retas.

---

### 13. Etapa 13: ESP-NOW no Robô e Consolidação da Ponte (16/11/2026)

* **Problema:** a FSD declarava o ESP-NOW como parte da versão oficial e o gateway existia, mas o firmware do robô **não tinha** nenhum código ESP-NOW (0 referências a `esp_now`). A especificação prometia uma funcionalidade inexistente.
* **Implementação (`espnow_link.h`):**
  * Enlace bidirecional com o gateway ESP32: o robô envia a mesma telemetria em JSON (5 Hz, via `snprintf` em buffer de 200 bytes) e recebe comandos de texto.
  * Compatível com ESP-IDF v4 e v5 — a assinatura do callback de envio mudou no core 3.x (`(mac, status)` → `(tx_info, status)`); há guarda por `ESP_IDF_VERSION_MAJOR`.
  * Canal configurável (`ESPNOW_CHANNEL`), peer registrado e fallback em broadcast.
* **Integração:** os comandos `start`/`stop`/`pause`/`reset`/`dump` passaram a ser aceitos por **WebSocket e ESP-NOW**, com dispatch centralizado (um único ponto de consumo de cada flag). O dump do gravador é devolvido pelo canal que recebeu o pedido.
* **Ferramenta `robo_monitor/gateway_espnow.py`:** ponte serial do gateway, aceita os cinco comandos pelo teclado, grava a telemetria em CSV e trata `TELEM:`/`MAC:`/`DBG:`.
* **Custo:** +9,5 KB de flash (1.051.735 bytes, 80%); RAM inalterada em 116.808 bytes (35%).
* **Pendência de validação:** o enlace ainda não foi testado de ponta a ponta com o hardware do gateway (há apenas um ESP32 disponível; o ESP32 não estava conectado).

* **Resultado da validação ponta a ponta (16/11/2026, gateway ESP32 clássico em COM18):**

  | Direção | Resultado |
  | :--- | :--- |
  | Robô → gateway (telemetria) | 1.472 pacotes em 40 s (5 Hz) |
  | PC → robô (`CMD:start`) | Confirmado; robô executou `RETA → PIVO → RETA` |
  | Dump do gravador → PC | 443 amostras, de `RETA` a `CONCLUIDO` |

  * Números do dump via ESP-NOW idênticos aos do Wi-Fi: pico 58,8 RPM, pivôs 89,6°–90,7° (média 90,12°, desvio 0,40°), yaw das retas −1,00° a +0,37°, ticks 10.449–10.505.
  * **Lição de depuração:** o gateway prefixa *todo* payload com `TELEM:`, inclusive o dump — as linhas chegam como `TELEM:REC,...`. Um filtro por `startswith("REC,")` retorna zero e faz parecer que o dump falhou. A ponte `gateway_espnow.py` agora distingue JSON de telemetria de linha `REC,`.
  * **Ajustes da validação:** o gateway passa a imprimir o MAC real via `esp_wifi_get_mac()` depois do modo Wi-Fi (antes saía `00:00:00:00:00:00`); o lote do dump por ESP-NOW caiu para 1 pacote/100 ms (rajadas descartam pacotes).

---

### 14. Etapa 14: Telemetria Adaptativa (16/11/2026)

* **Problema:** a telemetria era fixa em 5 Hz (`TELEM_INTERVAL_MS = 200`), insuficiente para análise dinâmica — um pico de RPM numa reta de 3,8 s tinha ~19 amostras. O gravador em RAM (20 Hz) cobria a análise profunda, mas o dashboard e o logger em tempo real continuavam grosseiros.
* **Risco identificado antes de mexer:** o envio WebSocket é bloqueante e o loop de controle roda a 50 Hz (20 ms). Subir a taxa custa ~1,5 ms por envio; a 20 Hz seriam ~3% do tempo.
* **Solução — taxa adaptativa:** em vez de taxa fixa, o firmware escolhe pelo estado:
  * `RETA`/`PIVO`: `TELEM_INTERVAL_MOV_MS = 50` (20 Hz);
  * `AGUARDO`/`CONCLUIDO`: `TELEM_INTERVAL_IDLE_MS = 500` (2 Hz).
  * Aplicado ao WebSocket **e** ao ESP-NOW.
* **Medição em bancada:** 20,1 Hz em movimento, 2,2 Hz em repouso.
* **Validação do impacto no controle (5 Hz → 20 Hz):**

  | Métrica | 5 Hz | 20 Hz |
  | :--- | :---: | :---: |
  | Pico de RPM | 58,8 | 57,9 |
  | Tempo por reta | 3,70 s | 3,80 s |
  | Pivô médio | +90,12° | +90,22° |
  | Desvio dos pivôs | 0,40° | 0,21° |
  | Amplitude dos pivôs | 1,09° | 0,58° |

  * O controle **não degradou**: a dispersão angular caiu pela metade. A diferença de ~1 RPM e 0,1 s está dentro da variação entre execuções (bateria, piso, posicionamento).
* **Lição de método:** o dump analisado vem do gravador em RAM (20 Hz), que já era 20 Hz antes — essa comparação **não** mede o efeito da telemetria WebSocket. O que ela prova é a ausência de degradação do controle. A medição direta da taxa (20,1/2,2 Hz) é que valida a telemetria.
* **Risco residual registrado:** o custo por envio multiplica com o número de clientes conectados; com 1 cliente fica em ~3% do tempo.

---

### 15. Etapa 15: Mapa 2D com Orientação Real (17/11/2026)

* **Problema (item 5 do TODO):** o mapa desenhava o rastro com `baseDeg` nominal por lado (0/270/180/90), então o erro angular real ficava mascarado — o traçado não refletia o desvio medido.
* **Solução:** integração do **rumo global real** (`g_yawAbs`) no firmware:
  * A IMU zera o yaw a cada segmento (`resetYaw()`), então o rumo global é acumulado pelo delta entre amostras (`g_yawAbs += yaw - g_yawPrevAmostra`), com o delta zerado a cada segmento.
  * Enviado como `yawAbs` no WebSocket, no ESP-NOW e no gravador (nova coluna `yaw_abs_deg`).
  * O dashboard passou a usar esse rumo no lugar do `baseDeg`.
* **Referencial ancorado no `start`:** o `yaw_abs` é acumulado desde o boot e, após ~140 s parado, já havia derivado ~2,8°. Isso sozinho gerava **35 mm** de erro lateral em L1. O `start` (e o `reset`) agora fazem `g_yawAbs = 0`, reduzindo esse erro para **13 mm**.
* **Bug de sinal que a versão nominal escondia:** o quadrado ideal desenhado era **horário**, mas o trajeto real é **anti-horário**. O BMI160 tem o eixo Z para cima, logo yaw positivo = anti-horário (regra da mão direita); o mapa usa ângulos horário-positivos (0 = +Y, 90 = +X). O rumo renderizado passou a ser `-yawAbs`. Com o `baseDeg` nominal, o desenho e a referência errados se cancelavam — por isso o bug passou despercebido.
* **Validação no solo (robô no solo, autorização explícita do usuário):**

  | Métrica | Valor |
  | :--- | :--- |
  | `yaw_abs` | 0 → 89,6 → 178,7 → 268,0 → 357,4 |
  | Erro por lado | 13 / 20 / 18 / 14 mm |
  | Fechamento | 14 mm |
  | Pico de RPM | 54,2–55,1 (média 54,5) |
  | Pivôs | 89,78–90,98° (desvio 0,46°) |

  * No browser, o rastro verde ocupa X −6..508 / Y 3..512 e o quadrado ideal X 86..314 / Y 86..314 (pixels) — sobreposição direta.
* **Custos:** o campo novo (`int16_t`, graus × 10) levou a `RecSample` de 32 para 36 bytes por alinhamento; o buffer do gravador foi ajustado de 2000 para **1984 amostras** (99,2 s) para caber na DRAM. Compilação: 1.052.431 bytes (80%) flash, 124.240 (37%) RAM.
* **Lição de método (duas):**
  1. **Teste com o robô suspenso não valida odometria.** Em duas rodadas o yaw ficou zerado porque o robô estava suspenso para gravação — as rodas giram, mas o corpo não. A partir de agora, toda validação de orientação exige confirmação explícita de que o robô está no solo.
  2. **Não inferir a direção do movimento a partir de um comentário de código.** A correção do quadrado ideal foi feita a partir de `g_sentidoGiro = 1 // Horário`, que não correspondia ao mundo real. A sequência de pontos já havia sido definida pelo usuário e estava correta no código original.

---

### 16. Etapa 16: Chart.js Local (17/11/2026)

* **Problema (item 4 do TODO):** o dashboard carregava o Chart.js de CDN (`cdn.jsdelivr.net`). Sem upstream no AP, os gráficos não carregavam — só o mapa 2D (Canvas puro) funcionava.
* **Solução:** o Chart.js 4.5.1 (UMD minificado) passou a ser servido pelo próprio ESP32.
  * Novo `chartjs_asset.h` (gerado): o pacote em PROGMEM como array de bytes.
  * Nova rota HTTP `/chartjs.min.js` com `Content-Type: application/javascript`.
  * O `<script src>` do dashboard aponta para `/chartjs.min.js`.
* **Decisão — gzip:** o pacote minificado tem **208 KB**. A partição de app é de 1,25 MB e o sketch já ocupava 1.052 KB (80%), então sobravam ~258 KB. Servir sem compressão deixaria só ~50 KB de folga. Com **gzip** o pacote cai para **70,8 KB**, sobrando ~188 KB. A rota responde `Content-Encoding: gzip` e o browser descomprime.
  * Alternativa recusada: SPIFFS/LittleFS — exigiria formatar e manter um filesystem, mais peças móveis para o mesmo resultado.
* **Custo de build:** o array de 70,8 KB ficou em `chartjs_asset.cpp` (o header tem só a declaração). Assim editar o dashboard não recompila o asset: **editar `wifi_telemetry.h` caiu de 4m26s para 1m04s**. Regenerar o asset é a única ocasião em que o `.cpp` é tocado. O tempo de execução não é afetado.
* **Licença:** Chart.js é MIT; o aviso de licença está no header gerado.
* **Reprodutibilidade:** `ferramentas/gerar_chartjs_asset.py` baixa (ou lê) o UMD min, aplica gzip e regenera `.h` + `.cpp`.

---

### 17. Etapa 17: Testes Automatizados e CI (17/11/2026)

* **Problema (item 6 do TODO):** nenhuma validação automática. Toda mudança dependia de teste manual em solo — e o projeto já foi vítima disso: o replay quebrou duas vezes quando o número de colunas do dump mudou (12→13→14), e o teste da antecipação de 0,7° foi descartado porque o robô estava suspenso.
* **Escopo escolhido (primeira leva):** o que é puro e tem alto impacto. Ficaram de fora, por enquanto, o critério de corte do pivô (mexe no laço de controle), o perfil trapezoidal e o `yawParaRumo()` do dashboard (JS).
* **O obstáculo:** a lógica vivia embutida em `.ino`/`.h` que incluem `Arduino.h`. Solução em duas partes:
  * `firmware_robo2wd_v4/robo_matematica.h` — `ticksParaMm()` e `ticksParaArcoPivo()` extraídas do `iniciarMovimentoReta/Curva`. **Fórmulas idênticas**; o binário resultante tem o mesmo tamanho (1.123.859 bytes).
  * `tests/native/Arduino.h` — stub mínimo. Na prática os headers só usam `PI` e `abs()`; se precisarem de mais, o stub cresce.
* **Testes criados:**
  * `tests/native/test_cinematica.cpp` — **12 testes** sobre os headers **reais** (nada de fórmula copiada): `MM_POR_PULSO`, 500 mm → 10417 ticks, pivô de 90° → 1963 ticks, saturação da curva, pontos medidos em bancada e o feedforward de 55 RPM sob carga (208,6 µs).
  * `tests/python/test_ferramentas.py` — **11 testes**: replay do dump (13 colunas, valores preservados, contagem) e consistência de formato entre dump, logger, gateway e dashboard.
  * `tests/native/rodar.py` — compila e executa; escolhe `CXX`, `ziglang` (pip) ou `g++`/`clang++`.
* **CI:** `.github/workflows/ci.yml`, dois jobs:
  * `testes` — Python + nativo.
  * `build` — gera `secrets.h` a partir do exemplo e compila o firmware do robô **e** o gateway (`arduino/compile-sketches`).
* **Validação local:** 12/12 nativos e 11/11 Python passando; firmware 1.123.859 bytes (85%), gateway 885.292 bytes (67%); YAML validado.
* **Observação de formato descoberta:** o CSV do gateway tem **14** colunas (inclui `total_lados`, campo `of` do JSON) e o do replay tem **13** (o dump não grava `total_lados` para economizar RAM). Não é bug — fica documentado nos testes.
* **Próximo passo sugerido:** extrair `atingiuMetaPivo()` para testar o corte do pivô. É o teste mais valioso (a antecipação de 0,7° e a guarda de 200 ticks foram calibradas por tentativa) e o mais sensível.

---

### 18. Etapa 18: Validação do Refactor de Cinemática e a Calibração do Giroscópio (17/11/2026)

* **Objetivo:** confirmar em solo que a extração de `ticksParaMm()`/`ticksParaArcoPivo()` para `robo_matematica.h` (Etapa 17) não mudou o comportamento.
* **Resultado direto no robô:** o dump grava `ticks_alvo`, que é a saída das funções extraídas. Nos dois testes, `RETA = 10417` e `PIVO = 1963` — **idêntico**. As distâncias reais das retas (503 mm) e os ângulos de pivô (~90°) também coincidiram.
* **Primeira rodada (boot contaminado):** fechamento de **337 mm**, com deriva de **~13° por reta**. O indício: a assimetria de ticks **inverteu de sinal** (de −55 para +146) e o PWM médio caiu de 1710 para 1686 µs com o RPM subindo de 54,5 para 62 — coerente com a bateria nova, mas não explicava a inversão.
* **Causa-raiz:** o robô havia reiniciado e a bateria fora trocada. A calibração do giroscópio (`imu.calibrateGyro(150)`) roda **no boot** — com o corpo em movimento, o bias resultante faz o controlador "acreditar" que está girando. O refactor foi descartado como causa.
* **Segunda rodada (boot com o robô parado), mesmo firmware:**

  | Métrica | Bateria anterior | Boot contaminado | **Recalibrado** |
  | :--- | :---: | :---: | :---: |
  | Deriva por reta | −0,4 a −1,4° | −12 a −14° | **+0,15 a −0,88°** |
  | Erro por lado | 13/20/18/14 mm | 70/203/302/337 mm | **5/9/10/5 mm** |
  | Fechamento | 14 mm | 337 mm | **5 mm** |
  | Pico de RPM | 54,5 | 62,1 | 60,4 |
  | Pivôs | 90,20° ± 0,46 | 90,05° ± 0,63 | 90,40° ± 0,50 |

* **Conclusão:** o refactor é behavior-identical e o **melhor resultado do projeto foi obtido com ele** (5 mm de fechamento, contra 14 mm do teste anterior).
* **Requisito operacional novo:** o robô deve ser ligado com o **corpo parado** e não pode ser tocado nos primeiros segundos (boot + calibração + Wi-Fi + armamento do ESC). Isso passa a ser pré-requisito de qualquer teste em solo.
* **Efeito colateral observado:** a bateria nova eleva o RPM de cruzeiro de ~54,5 para ~60,4. O `VELOCIDADE_CRUZEIRO_RPM` continua 55 e o feedforward compensa — a trajetória segue precisa, mas vale monitorar.

---

### 19. Etapa 19: Teste do Critério de Corte do Pivô (17/11/2026)

* **Objetivo:** travar os três mecanismos do critério de parada do pivô, que até então só existiam inline no laço de controle — calibrados por tentativa e erro e invisíveis a regressão.
* **Extração:** `atingiuMetaReta()` e `atingiuMetaPivo()` em `robo_matematica.h`, com as expressões idênticas. As constantes `MIN_TICKS_PIVO` (200) e `PIVO_FALLBACK_FATOR` (1,15) saíram do corpo da função para `config.h`, onde ficam visíveis e testáveis. O `.ino` passou a usar uma única expressão ternária.
* **Cobertura — 17 testes:**
  * **Guarda de 200 ticks**: 150 e 199 ticks não param, mesmo com yaw de 89,9° e 95,0°; 200 ticks com 89,3° para.
  * **Antecipação de 0,7°**: corta em 89,30°; 89,29° não corta.
  * **Fallback 1,15× (2257 ticks)**: para com yaw de 80°; 2256 não para. É a rede de segurança contra giro infinito se a IMU falhar.
  * **Sem IMU**: para por ticks (1963 sim, 1962 não).
  * **Reta**: 10417 sim, 10416 não.
  * **Fixtures reais** dos quatro pivôs medidos no solo (1969/89,79°, 1973/90,41°, 1988/91,17°, 1983/90,24°) — todos disparam, e verifica-se que **não disparariam antes** do ponto observado. É o teste de caracterização: amarra o comportamento medido em vez de um valor inventado.
* **Ferramenta:** `tests/native/rodar.py` passou a compilar e rodar cada teste como executável separado (dois arquivos com `main` não linkam juntos).
* **Validação:** 29 testes nativos (12 de cinemática + 17 de pivô) e 11 Python, todos passando. Firmware compila com 1.123.839 bytes (85%) — 20 bytes a menos que antes da extração.
* **O que o teste NÃO cobre:** se 0,7° é a antecipação *ideal*. Ele garante que o critério faz o que está escrito; a calibração continua sendo validada em solo.

---

### 20. Etapa 20: Validação em Solo do Refactor do Critério de Corte (17/11/2026)

* **Objetivo:** confirmar que a extração de `atingiuMetaReta()`/`atingiuMetaPivo()` para `robo_matematica.h` não alterou o comportamento do pivô.
* **Método:** três execuções do quadrado no solo, com boot parado, comparando pivôs, fechamento e deriva.
* **Resultado:**

  | Execução | Fechamento | Erros/lado | Pivô médio | Desvio | Ticks no corte | RPM |
  | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
  | 1ª (bateria nova) | 5 mm | 5/9/10/5 | +90,40° | 0,50 | 1978 | 60,4 |
  | 2ª (pós-refactor) | 16 mm | 12/21/17/16 | +89,98° | 0,39 | 1951 | 59,6 |
  | 3ª | 9 mm | 7/12/12/9 | +90,31° | **0,20** | 1984 | 60,5 |

* **Conclusão:** o **pivô é estável** — média de 90,23° com amplitude de apenas **0,43°** nas três execuções, e a 3ª apresentou o menor desvio. O fechamento varia de 5 a 16 mm conforme a **deriva nas retas** (−0,15 a −0,88°), que é o fator dominante e não tem relação com o critério de corte. A 2ª execução era a ponta alta da dispersão natural.
* **Granularidade:** o corte é verificado a 50 Hz com o robô girando a ~56°/s, logo a resolução é de ~1,1° por iteração — a diferença observada (0,43°) está dentro de um quantum do laço.
* **Fechamento do item 5 do TODO:** 29 testes nativos + 11 Python, CI configurada e firmware validado em solo.

---

### 21. Etapa 21: A/B da Correção de Yaw por IMU (18/11/2026)

* **Motivação:** o usuário observou que a trajetória voltou a apresentar desvio nas retas e direção final diferente da inicial, e levantou a hipótese de que o ângulo medido pela IMU estaria atrapalhando.
* **Método:** A/B em solo, mesmas condições (boot parado, mesmo piso). Variante temporária com `IMU_KP_YAW_RETA = 0.0f` (gravada e depois restaurada para 2.0). Métrica: soma dos módulos dos erros por lado (melhor indicador de precisão, pois o fechamento pode ser cancelamento de erros em sentidos opostos).

  | Execução | Soma \|erros/lado\| | Fechamento | Direção final | Deriva por reta |
  | :--- | :---: | :---: | :---: | :--- |
  | A — kp = 2,0 | **22 mm** | 11 mm | **−0,83°** | +0,44 / −0,18 / −1,02 / −1,11 |
  | B1 — kp = 0,0 | 81 mm | 8 mm | −1,70° | −1,46 / −0,77 / +0,02 / +0,12 |
  | B2 — kp = 0,0 | **114 mm** | **40 mm** | **−6,10°** | −0,99 / −1,20 / −2,09 / −1,42 |

* **Conclusão:** a correção de yaw por IMU é **essencial**, não prejudicial. Sem ela o desvio **acumula ao longo do quadrado** (na B2 a direção final ficou 6,1° fora) e a soma dos erros foi 4–5× maior. O ganho original (2,0) foi mantido.
* **Hipótese descartada:** o sensor não é a causa do desvio residual.
* **Causa real do desvio residual:** **assimetria mecânica entre os motores** — M1 consistentemente mais lenta (−18 a −62 ticks em ~10.450, ou 0,2–0,9% de diferença de velocidade), o que gera uma curva lenta e constante. O clampe da correção é ±50 µs e o uso observado é ~22 µs, ou seja, **há margem para aumentar o ganho**.
* **Contexto histórico:** a deriva por reta variou entre **0,24° e 7,95°** em 13 execuções desde 12/11. As execuções recentes estão entre as melhores — não houve degradação, há variação.
* **Próxima alavanca:** aumentar `IMU_KP_YAW_RETA` (2,0 → 3,0–4,0) e/ou o clampe (±50 → ±80 µs).

---

### 22. Etapa 22: Tentativa de Aumentar o Ganho de Yaw (18/11/2026)

* **Objetivo:** ver se mais autoridade na correção de yaw melhora a precisão. O clampe (±50 µs) estava sendo usado em ~22 µs, havendo margem.
* **Variante:** `IMU_KP_YAW_RETA` 2,0 → 3,5 e clampe 50 → 80 µs (a macro `SYNC_CLAMP_US` foi criada nessa ocasião).

  | Métrica | kp = 2,0 | kp = 3,5 |
  | :--- | :---: | :---: |
  | Desvio de direção por lado | +0,32 / +0,08 / +0,55 / +1,21° | +1,11 / +0,61 / −0,83 / +0,73° |
  | \|desvio\| médio | **0,54°** | 0,82° |
  | Comprimento dos lados | 503/500/503/499 (amp. 4 mm) | 503/494/497/511 (amp. 17 mm) |
  | \|deriva\| média | 0,69° | **0,48°** |
  | Oscilação do yaw (σ) | 0,57 | **0,36** |
  | Direção final | −0,83° | **+0,40°** |
  | Soma \|erros/lado\| | **22 mm** | 39 mm |

* **Resultado: negativo.** O ganho maior deixou o controle mais rígido (menos oscilação, deriva mais uniforme, melhor direção final), mas **piorou a forma do quadrado** — maior desvio de direção por lado e lados menos uniformes. Com n=1, a diferença é pequena, mas não há evidência de ganho.
* **Decisão:** mantido `IMU_KP_YAW_RETA = 2.0` e clampe 50 µs. A macro `SYNC_CLAMP_US` permanece (higiene, comportamento idêntico — binário com o mesmo tamanho).
* **Conclusão mais ampla:** entre remover a correção (piora muito: 22 → 81–114 mm) e aumentá-la (não melora), o valor vigente está num ponto razoável. **O limite atual é mecânico**, não de ganho de controle.

---

### 23. Etapa 23: Diagnóstico de Rumo — IMU × Odometria (18/11/2026)

* **Motivação:** o usuário mediu no chão (régua e transferidor) **~15 cm de fechamento e ~30° de erro de direção final**, enquanto a telemetria reporta **~11 mm e ~0,8°**. A suspeita era do sensor (IMU). O mesmo comportamento se repete em vários testes.
* **Verificação prévia (logs já existentes):** comparando o yaw da IMU com o yaw por odometria dos encoders, os dois **concordam** — por segmento a diferença é de 1–2° por pivô, e numa volta completa a odometria acumula ~3% a menos (5–10°). Nada disso explica 30°. Ou seja: a telemetria é internamente consistente, mas existia uma divergência sistemática não medida.
* **Implementado (a "ferramenta auxiliar de diagnóstico" pedida):**
  * `g_yawOdom` — rumo global integrado dos **ticks com sinal** (`ticksDeltaParaGraus()` em `robo_matematica.h`), fonte **independente** da IMU. Hoje tudo usava `abs()`.
  * `diverg = yawAbs − yawOdom` e `gyroBias` — publicados no WebSocket, no ESP-NOW e no gravador.
  * **Painel de diagnóstico no dashboard:** rumo IMU × rumo odometria, divergência (alerta acima de 5°) e bias do giro (alerta acima de 0,5 °/s).
  * **Autoteste de boot:** depois da calibração, mede a taxa de yaw parada por 2 s **sem a zona morta de ruído** (0,25 °/s — que é justamente o que a esconde). Boot contaminado aparece como `gyroBias` alto, com aviso no Serial e no dashboard.
* **Custo:** +6 bytes por amostra no gravador (4 bytes úteis após o alinhamento da struct); `REC_MAX_SAMPLES` 1984 → **1700** (85 s) para caber no DRAM. Compilação: **1.126.747 bytes (85%) flash, 120.840 (36%) RAM**.
* **Testes:** 4 novos testes nativos da odometria (pivô de 90°, reta nula, roda parada, sinal anti-horário) e 3 novos testes Python de formato (16 colunas no replay, 17 no gateway, colunas de diagnóstico). **16 + 17 nativos e 12 Python passando.**

---

### 24. Etapa 24: A inércia do pivô — a causa real do desvio (18/11/2026)

* **Motivação:** o usuário mediu no chão **~15 cm de fechamento e ~30° de erro de direção**; a telemetria reportava **~11 mm e ~0,8°**. A suspeita era a IMU.
* **Diagnóstico (Etapa 23):** rumo por odometria (`g_yawOdom`), divergência IMU × odometria, bias do giroscópio no boot, e os comandos `📏 Reta 500` / `🔄 Pivô 90`.
* **Descoberta: a IMU estava certa.** O firmware **parava de medir exatamente no instante do corte**, e a **inércia de frenagem** (~5–9° por pivô) ficava invisível. Por isso as calibragens antigas — feitas pelo yaw da IMU — concluíram que 0,7° de antecipação bastava.
* **A inércia CRESCE quando se antecipa o corte** (o robô para mais rápido):
  | Antecipação | Corte | Inércia | Giro real |
  | :--- | :---: | :---: | :---: |
  | 0,7° | 89,3° | ~5,7° | ~95° |
  | **5,7°** | 84,3° | 7,2° | **91,5°** (melhor ponto) |
  | 6,8° | 83,2° | 9,0° | 93,1° |
* **Correção definitiva:** `VELOCIDADE_GIRO_RPM` 35 → **25 RPM** (menos inércia) + `PIVO_ANTECIPACAO_GRAUS` **5,7°**. Resultado: inércia 5,23° e **giro real 90,32°**.
* **Resultado no quadrado:** fechamento **12,2 mm** (antes ~150 mm) · erro de direção **−0,46°** (antes ~30°) · pivôs 88,5–91,7° (média 89,89°) · lados ~503 mm.
* **Instrumentação:** `inercia`, `inerciaOdom` e `yawReal` na telemetria. A inércia fica em **acumuladores separados** — somá-la ao rumo global corrompia o mapa, porque a IMU deriva ao parar os motores (~4,4° em 4 s na reta).
* **Correção de Wi-Fi:** `g_wifiOk` era setado uma única vez no `setup()` e nunca re-verificado; uma queda de Wi-Fi deixava o dashboard "Desconectado" até um reboot. Agora o `loop()` vigia `WiFi.status()` e reconecta a cada 5 s.
* **Bug do dashboard:** um `)` a mais em `ine.toFixed(1))` quebrava o JavaScript inteiro **em silêncio** (gráficos, badge e mapa paravam de atualizar). Corrigido e protegido por `test_js_do_dashboard_compila`, que compila o `<script>` inline do dashboard com `node --check`.

---

### 25. Etapa 25: Rumo real — o `yawReal` e o mapa 2D (19/11/2026)

* **Dois defeitos no mesmo tema:**
  1. O `yawReal` era `g_yawAbs + g_inerciaImu` — ou seja, somava a inércia **apenas do último segmento**. O rumo final ficava ~14° errado.
  2. O rastro do mapa usava `yawAbs` — o rumo **congelado no corte**. Como cada pivô corta em ~84° e a inércia completa ~90°, o traçado saía **torto ~5° por pivô** (o quadrado abria ~1,6°/lado e não fechava).
* **Correção:** `g_inerciaTotal` acumula a inércia de **todos** os segmentos (zera só no `start`), e `yawReal = g_yawAbs + g_inerciaTotal`. O mapa passou a usar `yawReal` (com fallback para `yawAbs` em firmware antigo).
* **Alerta de divergência:** o limiar de 5° disparava sempre, porque a divergência **acumulada** é normal (~5° por pivô × 4 = ~20°). Limiar → **30°**.
* **CSV do dashboard** ganhou `yawReal` e `inercia`.
* **Teste novo:** `test_mapa_usa_o_rumo_real` (garante que o mapa usa `yawReal` e não `yawAbs`).
* **Validação no solo:** fechamento de **7,8–8,7 mm**, lados de 503–504 mm pelos ticks, pivôs 88,2–90,7° (média ≈ 89,7°), erro de direção −1,3° a −2,4°. O mapa fechou em ~7 mm com o rumo final em 2,76° e extensão 500 × 500.

---

### 26. Resumo da Estrutura Atual do Repositório
* **`firmware_robo2wd_v4/`:** **Versão Oficial Atual e Ativa** (Wi-Fi, WebSocket, Dashboard Web e Fusão IMU).
* **`gateway_espnow/`:** Firmware de gateway para ESP32 (Ponte ESP-NOW <-> USB).
* **`robo_monitor/`:** Ferramentas Python de recepção, visualização e armazenamento de telemetria.
* **`legacy/`:** Contém as versões históricas preservadas:
  * `firmware_robo2wd/` (Versão 1 — software ISRs);
  * `firmware_robo2wd_v2/` (Versão 2 — hardware bloqueante);
  * `firmware_robo2wd_v3/` (Versão 3 — FSM não-bloqueante + IMU com fio).
* **`diag_pcnt/`:** Utilitário oficial de diagnóstico e validação dos encoders em hardware.
* **`diag_i2c_bmi160/`:** Utilitário de diagnóstico I2C da IMU Bosch BMI160.
* **`calib_imu_polaridade/`:** Ferramenta de validação da polaridade do eixo Z da IMU.
* **`diag_motor_curve/`:** Utilitário de bancada que levanta a curva PWM × RPM dos motores (com Wi-Fi/WebSocket, buffer em RAM e página web), usado para decidir entre ajuste de PID e recalibração de ESC.
* **`robo_monitor/`:** Ferramentas Python: `robo_ws_logger.py` (telemetria + `--replay` de dump para CSV), `capturar_dump.py` (dump via serial) e `capturar_dump_wifi.py` (dump via WebSocket, com reconexão), `gateway_espnow.py` (ponte serial do gateway).
* **`tests/`:** Testes automatizados sem hardware — `tests/native/` (16 + 17 + 9 verificações sobre cinemática, o critério de corte do pivô e o formato do dump) e `tests/python/` (18 testes de ferramentas, cabeçalhos e do JS do dashboard). Rodados no CI.
* **`ferramentas/`:** Geradores de assets (ex.: `gerar_chartjs_asset.py`, que publica o Chart.js gzip em PROGMEM).

## 📄 Atualizações Recentes (24/11/2026)

### Firmware — travamento do laço durante a trajetória

O robô passou a perder a trajetória no solo: o laço de controle congelava por ~1 s com os motores no último PWM (o robô continuava girando/andando e saía do previsto). Medido com o campo `lm` da telemetria (maior intervalo entre iterações do `loop()` desde a última amostra):

- Travamentos de **917 ms, 1062 ms** e **2080–2496 ms**, sempre com os motores ligados; parado, o `lm` fica em 4–7 ms.
- O fenômeno **não é regressão** da Revisão nº 1: o log de 19/11 (`quadrado_mapa2`) já trazia um buraco de **2080 ms**, com a RETA L2 passando de 7.597 para 16.245 ticks durante o congelamento e o rumo derivando −10°.
- **Causa raiz:** a publicação de telemetria fazia **escrita síncrona no socket TCP dentro do laço de controle**. O campo `si` mostrou que 3 de 3 travamentos estavam na seção de telemetria (`si=2`), com duração igual à do `lm` (~917/754/2143 ms) — tempo de retransmissão TCP, quando o peer não drena. O laço congelava com os motores no último PWM.
- **Correção definitiva (`wifi_telemetry.h`):** toda a I/O de rede saiu do laço. Uma tarefa dedicada (`telem`, core 0, prioridade mínima) atende o socket (`handle()`), publica a telemetria e emite a telemetria ESP-NOW; o laço apenas enfileira pacotes (`agendarTelemetria()`, que nunca espera — descarta se a fila encher). Um mutex serializa o acesso a `_ws`/`_http`.
- **Correção parcial anterior (`imu_bmi160.h`):** `Wire.setTimeOut(5)` e barramento de 400 kHz → **100 kHz**. O timeout padrão do driver é 1000 ms por transação e os motores escovados injetam EMI no I2C — era um travamento real, mas não o dominante.
- **Validação:** 4 quadrados consecutivos com `lm` máximo de **11–12 ms** (o laço nunca bloqueou), mesmo com um buraco de **1750 ms** na cadência da telemetria — a rede falhou sem afetar o controle. Fechamento de 6,4–21,4 mm (média 12,9) e erro de rumo de até 2,2°, com a bateria a 7,82–7,84 V.

### Diagnóstico permanente na telemetria

Além do `lm`, a telemetria passou a publicar **`sr`** (duração do pior bloco do laço) e **`si`** (qual bloco: 1 Wi-Fi/WS, 2 telemetria, 3 gravador, 4 bateria, 5 controle/FSM). Travamentos futuros são localizados sem adivinhação.

### Precisão depende da carga da LiPo

Medição em bancada/solo com 4 pivôs: a **8,20 V** o giro real médio foi **90,24°** (soma 360,96°); a **7,46 V** caiu para **89,14°** (356,58°). O ponto de corte não muda — o que varia é a inércia (4,96° contra 3,97°). Testes de precisão devem rodar com a LiPo carregada.

## 📄 Atualizações Recentes (23/11/2026)

### Firmware — resolução dos bugs da Revisão nº 1 (seção 1)
- **Dump remoto corrigido na raiz:** o `snprintf` tinha **17 conversões para 16 argumentos** (UB, coluna espúria); agora 16 × 16, com `_dumpLinha` de 96 → 160 bytes e aviso de truncamento.
- **Dump por serial sem reset:** despejo em lotes com cessão que alimenta o Task Watchdog (antes ~13 s bloqueados, acima do WDT de 5 s).
- **STOP via WebSocket funcional:** o ramo `"stop"` passou a setar `_newCommand`; ganhou botão **⏹ STOP** no dashboard. Validado em solo (`RETA → CONCLUIDO`).
- **`reancorarTrajetoria()`:** um único ponto de reancoragem; o restart por serial do `CONCLUIDO`, que não reancorava nada, agora reancora.
- **`rpmAlvo` trapezoidal real:** a telemetria reporta a rampa (medido: 20 → 55 RPM na reta, 55 → 23,6 na desaceleração), não mais o valor fixo.
- **Pivô:** novo `SYNC_CLAMP_PIVO_US` (35 µs), mantendo o comportamento validado.
- **Código morto removido:** `ESPNOW_LINK_TIMEOUT_MS` e `g_lastEspnowRx` (prometiam um watchdog inexistente); comentários de convenção de giro alinhados à real (yaw positivo = anti-horário).
- **ESP-NOW:** envio ajustado para exatamente `n` bytes (antes `n+1` estourava o limite de 250).

### Testes
- `tests/native/test_recorder.cpp` — formato do dump, cabeçalho de 16 campos, truncamento e última coluna.
- `TestFormatStrings` — audita todas as chamadas `snprintf`/`printf` do firmware contra o número de argumentos (15 chamadas, 0 divergências). Foi este teste que revelou o bug do `snprintf`.
- `test_stop_via_ws_seta_a_flag` e `test_dashboard_tem_botao_de_stop`.

## 📄 Atualizações Recentes (27/11/2026 — frenagem ativa)

- **Motivação:** com antecipação de reta calibrada, o quadrado fechava geometricamente (2,8–17,6 mm) mas os lados ainda erravam ~17–20 mm por inércia pós-corte, e os pivôs tinham salto de yaw de ~2° no corte. Duas alavancas foram consideradas: antecipação adaptativa por velocidade (opção 1) e frenagem ativa no corte (opção 2). O usuário escolheu a opção 2.
- **Implementação:** novo subestado `SUB_FRENAGEM` na FSM entre o movimento e a pausa. Ao atingir a meta, o firmware aplica um pulso de 1400 µs por 60 ms e só depois vai ao neutro. `FRENAGEM_ATIVA`, `FRENAGEM_PWM_US`, `FRENAGEM_TEMPO_MS` em `config.h` permitem desligar/ajustar sem recompilar lógica. A inércia é integrada durante a frenagem para manter o rumo real do mapa.
- **Primeira tentativa (frenagem igual nas duas rodas) falhou no pivô:** aplicar 1400 µs nas duas freava a roda que vinha em frente, mas acelerava a que já vinha em ré — o giro **aumentava** ~2° (pivôs 94,0°, fechamento 104 mm). Corrigido com frenagem espelhada: na reta 1400/1400, no pivô 1400/1600 (ou 1600/1400 conforme `g_sentidoGiro`). O salto pós-corte caiu de ~2,2° para ~0,3°.
- **Calibração da antecipação do pivô:** com frenagem o corte por IMU passou a em ~86°; testar 5,7° → 3,7° reduziu o corte mas o giro final quase não mudou (92,6° vs 92,3°). Bateria 7,58 V → 7,89 V só melhorou a consistência (desvio 0,38° → 0,18°), não a média. Reduzir o pulso de 120 → 60 ms melhorou os lados (496,1 → 499,2 mm) e o fechamento (60,9 → 55,8 mm), mas os pivôs seguiram em ~92,2°. Conclusão: o resíduo ~2° vem da rampa de desaceleração do pivô, não da antecipação nem da duração do pulso. Manter 3,7° + 60 ms (melhor resultado global).
- **Erro de método registrado:** um quadrado foi rodado imediatamente após gravar firmware, com o robô ainda suspenso. O corpo não girou, o critério IMU nunca disparou e a parada caiu no fallback de ticks: dump com pivôs −0,04° e trajetória reta. **Descartado.** Regra fixada: nunca testar no solo logo após gravar — esperar o usuário colocar o robô no solo e confirmar.
- **Dashboard:** gráficos passaram a ignorar amostras ociosas. O painel recebe 2 Hz de telemetria com o robô parado; empurrar esses quadros enchia o buffer de 2400 amostras e fazia a série real sumir para a esquerda. Agora só `RETA`/`PIVO` alimentam os gráficos, cada nova execução limpa o histórico e zera o relógio (tempo relativo ao início do movimento). Validado no navegador: 20 quadros `CONCLUIDO` → 0 amostras; novo `RETA` → histórico limpo com `t=0.0s`; 10 quadros `AGUARDO` → histórico inalterado.
- **Documentação:** README, FSD, Manual Técnico, Diário e TODO atualizados; lição sobre teste com robô suspenso registrada no skill `esp32-robot-bringup`.

## 🔧 Toolchain Arduino (15/12/2026)

- **Ferramentas de programação verificadas e instaladas:** `arduino-cli` 1.5.1
  em `C:\Users\luneq\bin\` (cópia do binário do IDE) com config
  `AppData\Local\arduino2wd\arduino-cli.yaml` apontando as bibliotecas para
  `AppData\Local\arduino2wd-user\libraries` (o sandbox não escreve em
  `Documents\Arduino`). WebSockets 2.7.2 e ArduinoJson 7.4.3 instaladas;
  core ESP32 3.1.2 já disponível em `Arduino15`.
- **Compilação real do firmware e do gateway com o core 3.1.2:** antes não era
  possível saber se o código compilava. Firmware: 1.156.632 B / 119.140 B RAM.
  Gateway: 894.928 B / 44.500 B RAM.
- **Bug de compilação encontrado e corrigido:** o callback de *envio* ESP-NOW
  usava `(wifi_tx_info_t*, status)` sob guarda `ESP_IDF_VERSION_MAJOR >= 5`, mas
  o `esp_now_send_cb_t` do IDF 5.3 continua `(const uint8_t *mac, status)`.
  A assinatura mudou só no callback de *recepção* (`esp_now_recv_info_t`).
  Corrigido em `espnow_link.h` e no `gateway_espnow.ino` — sem isso o build
  falhava com "invalid conversion from void (*)(const int*, ...)".
- **Partições no CLI (verificado):** com `--board-options PartitionScheme=custom`
  o `arduino-cli` 1.5.1 lê o `partitions.csv` do sketch e o `partitions.bin`
  gerado tem app0 em 0x010000/0x3C0000 (3,75 MB), nvs/otadata/spiffs/coredump
  no mapa do projeto. O "Maximum is 16777216" é apenas o
  `upload.maximum_size` do board option custom; com
  `--build-property upload.maximum_size=3932160` o relatório mostra 29%.
  Com PartitionScheme=Default o CSV do sketch é ignorado (app de 1,31 MB).

## 📄 Atualizações Recentes (15/12/2026)

- **Gravador passa a gravar `yawReal`:** a linha do dump e o cabeçalho CSV ganharam a coluna `yaw_real_deg` (yawAbs + inerciaTotal), na posição 10 — o mesmo rumo que o mapa do dashboard desenha. Isso fecha a lacuna apontada na Revisão de Engenharia (item 3.5): até então o registro do teste no solo não tinha o rumo real, só `yawAbs` congelado no corte.
- **Teste nativo reforçado:** `tests/native/test_recorder.cpp` passou a conferir (a) o número de campos do cabeçalho (17), (b) a ordem das colunas na linha (`yawAbs,yawOdom,diverg,gyroBias,yawReal,rpm1,rpm2`) com `g_inerciaTotal = 5.0`, (c) o total de tokens da linha (`REC` + 17) e (d) que o rastro de 18 tokens cabe em `DUMP_LINE_MAX` sem truncar.
- **Formato:** `REC` + 17 campos = 18 tokens; linha típica 96 bytes, pior caso 142 (buffer 160). O logger WS (16 colunas) e o dashboard (19) seguem com seus formatos próprios — diferença agora documentada e travada por teste.
- **Documentação:** cabeçalho do gravador, Revisão de Engenharia (itens 3.5 e 3.8) e TODO atualizados.

## 📄 Atualização de Compatibilidade (18/12/2026)

- **CI V5:** a compilação com o ESP32 Arduino core 3.3.12 revelou a alteração do callback de envio ESP-NOW no ESP-IDF 5.5: o primeiro argumento passou de `const uint8_t*` para `const wifi_tx_info_t*`. O ambiente local (core 3.1.2 / IDF 5.3) ainda usa a assinatura anterior.
- **Correção:** callbacks do firmware V5 e do gateway agora selecionam a assinatura a partir de `ESP_IDF_VERSION`, mantendo compatibilidade com IDF 5.3 e 5.5+. A V4 arquivada permanece inalterada.
- **Validação local:** firmware V5 compilado com core 3.1.2 (1.156.992 bytes de flash, 119.144 bytes de RAM); gateway compilado (894.928 bytes, 44.500 bytes de RAM). Testes Python (21) e nativos concluídos sem falhas. O CI do novo commit deve confirmar o core mais recente.

## 📄 Registro V5 — logging por segmento e dashboard (25/12/2026)

- **Etapa 3 (resumo por segmento):** o gravador ganhou uma segunda tabela,
  `RecSegmento`, com ticks no corte e após a estabilização, timestamps de
  início/corte/fim, yaw de corte/final, inércia, bateria e status
  (0 concluído, 1 interrompido). O dump Serial/WS imprime linhas `SEG,...`
  depois das amostras `REC,...`; o ring tem 8 entradas (um quadrado) e é
  limpo no reancorar. O firmware publica o último resumo no JSON WS (`rs`,
  `rti`, `rtc`, `rte`, `rl`, `rt`, `rc1/2`, `re1/2`, `ryc`, `rye`, `ri`,
  `rv`, `rst`) e o limpa no início do próximo segmento. Parada remota,
  bateria crítica e estol gravam status 1.
- **Ferramentas:** `robo_ws_logger.py` grava `<sessao>_segmentos.csv` em tempo
  real (uma linha por resumo, sem duplicar os pacotes de 2 Hz); `--replay`
  escreve `<saida>_segmentos.csv` quando o dump tem linhas `SEG`. O CSV de
  amostras continua com 17 colunas, então dumps antigos não quebram.
- **Testes:** o nativo do gravador passou a conferir campos, ordem, corte
  único, status e tipo do resumo; o Python tem 4 casos novos (replay com/sem
  resumo, mapeamento do logger, deduplicação). Build: 1.162.564 B de flash
  (29%) e 124.576 B de RAM global (38%).
- **Etapa 4 (dashboard):** a exibição do segmento foi centralizada em
  `rotularSegmento()`: `CONCLUIDO` → "Concluído", `EMERGENCIA`/`FALHA` →
  "Interrompido", senão "Lado N de 4". Isso evita o "5 de 4" interno e
  cobre interrupção. `tests/python/test_dashboard.py` roda a função com Node
  (AGUARDO, lados 1–4, estados finais) e o teste de formato em
  `test_ferramentas.py` foi atualizado para a nova implementação.
- **Limite e próximo passo:** não houve ensaio no solo. É preciso gravar o
  firmware, colocar o robô no solo e rodar uma reta/pivô isolado com o novo
  logging para validar os CSVs. Nenhum parâmetro de movimento foi alterado.
  As Etapas 1, 2 e 5 seguem pendentes de medição física, com o protocolo no
  plano.

## 📄 Compensação dinâmica de tensão (`COMPENSACAO_VBAT_ATIVA = 1`) e teste com carga (29/12/2026)

- **Implementação:** `calcularFatorVbat(g_vbat)` em `robo_matematica.h` (`VBAT_REF_V = 7.50f`, *clamp* `[0.85, 1.15]`), escalando apenas o termo de feedforward (`ff`) em `pid_controller.h`. Gravado na `COM4` com `COMPENSACAO_VBAT_ATIVA = 1`.
- **Quadrado sem carga extra (`vbat`: `7.73 → 7.67–7.69 V`, `gyroBias = 0.000 °/s`, 398 amostras):**
  - Retas 1–4 (IMU): `-2.26°`, `-2.53°`, `-2.57°`, `-3.08°` (soma `-10.44°`)
  - Pivôs 1–4 (IMU): `91.13°`, `90.80°`, `91.24°`, `91.62°` (média `91.20°`, inércia `+5.96°`)
  - Fechamento: `yawReal = 354.34°`, `yawOdom = 348.48°` (`real − odom = +5.86°`), `diverg = -9.33°`.
- **Quadrado com carga extra (`vbat`: `7.65 → 7.61–7.62 V`, `gyroBias = 0.000 °/s`, 436 amostras):**
  - Retas 1–4 (IMU): `-2.14°`, `-0.64°`, `+0.18°`, `-0.82°` (soma **`-3.42°`**)
  - Pivôs 1–4 (IMU): `88.22°`, `89.12°`, `89.45°`, `89.74°` (média `89.13°`, inércia **`+4.50°`**)
  - Fechamento: `yawReal = 353.10°`, `yawOdom = 351.38°` (`real − odom = +1.72°`), `diverg = -9.89°`.
- **Observação:** o peso extra aumentou a aderência dos pneus (derrapagem menor, `real − odom` de apenas `+1.72°` e retas bem mais retas) e reduziu a inércia pós-corte nos pivôs (`5.96° → 4.50°`).

## 📄 Teste A/B 3×3 da fusão sensorial (29/12/2026)

- **Protocolo:** 3 quadrados consecutivos com `FUSAO_SENSORIAL_ATIVA = 1` (filtro complementar 1D em `robo_matematica.h`) seguidos de 3 quadrados consecutivos com `FUSAO_SENSORIAL_ATIVA = 0` (IMU pura `g_yawAbs`), via WebSocket (`ws://192.168.0.103:81/`).
- **Fusão ATIVADA (`gyroBias = -0.001 °/s`, bateria média `7.92 V`):**
  - 1/3: `yawReal = 348.10°`, `yawOdom = 344.97°`, `diverg = -13.20°`, `PIVO 4 = 89.97°`
  - 2/3: `yawReal = 353.51°`, `yawOdom = 349.61°`, `diverg = -12.79°`, `PIVO 4 = 91.55°`
  - 3/3: `yawReal = 362.63°`, `yawOdom = 349.12°`, `diverg = -7.33°`, `PIVO 4 = 92.20°`
  - **Médias:** `yawReal = 354.75°`, `|yawReal - 360| = 7.01°`, `diverg = -11.11°`.
- **Fusão DESATIVADA (`gyroBias = +0.002 °/s`, bateria média `7.85 V`):**
  - 1/3: `yawReal = 358.42°`, `yawOdom = 348.28°`, `diverg = -6.04°`, `PIVO 4 = 90.79°`
  - 2/3: `yawReal = 362.68°`, `yawOdom = 353.32°`, `diverg = -13.47°`, `PIVO 4 = 92.69°`
  - 3/3: `yawReal = 361.54°`, `yawOdom = 352.83°`, `diverg = -14.26°`, `PIVO 4 = 91.88°`
  - **Médias:** `yawReal = 360.88°`, `|yawReal - 360| = 1.93°`, `diverg = -11.26°`.
- **Decisão:** manter **`FUSAO_SENSORIAL_ATIVA = 0`** como padrão (já gravado na `COM4`), preservando o filtro complementar apenas em modo sombra na telemetria (`yawFundido`).

## 📄 Reativação do feedforward individual — melhor resultado V5 (28/12/2026)

- **Teste com fiação refeita:** `pid_controller.h` voltou a usar `curvaPWM_paraRPMMotor` (curvas individuais `CURVA_RPM_M1/M2`). Uma primeira tentativa foi descartada por movimento durante o boot (`gyroBias = -5.877 °/s`).
- **Quadrado válido via WebSocket (`gyroBias = 0.002 °/s`, bateria `7.49–7.55 V`):**
  - **Retas 1–4:** IMU `-1.14°`, `-1.66°`, `-0.83°`, `-0.46°` (soma **`-4.09°`**, metade dos `-8.37°` da curva média) | Odometria `-1.08°`, `-1.23°`, `-1.18°`, `-1.35°`.
  - **Pivôs 1–4:** IMU `90.41°`, `89.75°`, `90.33°`, `90.26°` (média **`90.19°`**, erro `+0.19°`).
  - **Fechamento angular:** `yawReal = 356.67°`, `yawOdom = 348.53°`, divergência no corte **`-8.02°`** (antes `-14.64°`).
- **Conclusão:** manter o feedforward individual e `PIVO_ANTECIPACAO_GRAUS = 5.7f` como configuração vigente da V5.

## 📄 Causa raiz confirmada (fiação) e restauração de `+=` (28/12/2026)

- **Investigação com bateria cheia (`7.82–7.91 V`):** mesmo após recarregar a LiPo 2S, tanto `-=` quanto `+=` apresentavam desvios elevados nas retas (`+38° a +51°` com `-=`; `+12° a +39°` com `+=`) e divergência final acima de `125°`, enquanto os pivôs seguiam consistentes.
- **Reversão do sinal:** `sync_corr` em `firmware_robo2wd_v5/firmware_robo2wd_v5.ino` foi revertido de `-=` de volta para o **`+=` original** da V4/V5.
- **Causa raiz física identificada:** revisão da fiação encontrou fios soltos. Após refazer a fiação (mantendo `+=`, `DIST_RODAS_MM = 111.9f`, `PIVO_ANTECIPACAO_GRAUS = 5.7f` e curva média), o comportamento voltou ao esperado no quadrado via WebSocket (`ws://192.168.0.103:81/`, bateria `7.62–7.65 V`):
  - **Retas 1–4:** IMU `-2.53°`, `-1.76°`, `-1.99°`, `-2.09°` | Odometria `-1.79°`, `-2.26°`, `-2.16°`, `-2.26°` (mesmo sinal e magnitude).
  - **Pivôs 1–4:** IMU `90.86°`, `91.47°`, `91.43°`, `91.54°` | Odometria `90.90°`, `88.15°`, `92.23°`, `88.05°`.
  - **Fechamento angular:** `yawReal = 356.92°` (erro `-3.08°`), `yawOdom = 350.86°` (diferença `real − odom = +6.06°`).

## 📄 Diagnóstico V5, core 3.1.2, calibração de bitola e correção de sinal na reta (27/12/2026)

- **Investigação dos testes anteriores (25/12/2026):** os logs de `robo_monitor/logs/` mostraram dois problemas: (1) IMU retornando `0.0°` / `+0.00 °/s` no teste das 19:15; (2) divergência severa de `53.78°` no teste das 21:43 (`yawReal 392.88°` vs `yawOdom 315.65°`), com IMU positiva e odometria negativa em todas as retas (chegando a `+15.32°` na reta 4).
- **Hardware da IMU validado:** `diag_i2c_bmi160` gravado na `COM4` confirmou a BMI160 genuína (`0x68`, Chip ID `0xD1`, `PMU_STATUS = 0x14`), com leituras estáveis em repouso e resposta correta ao movimento manual.
- **Robustez no boot da IMU (`firmware_robo2wd_v5/imu_bmi160.h`):** adicionadas 3 retentativas para leitura de `CHIP_ID`, delays alinhados ao utilitário de diagnóstico (`100 ms` no soft-reset, `10 ms` após ranges) e verificação/retentativa de `PMU_STATUS (0x03)` para garantir giroscópio em modo normal. Fiação da IMU também revisada fisicamente.
- **Regra rígida do core ESP32 (`esp32:esp32@3.1.2`):** a tentativa de compilar com `3.3.12` falhou no link por estouro de `.dram0.bss` (+2.088 B). O core `3.1.2` foi reinstalado e a regra foi registrada em `docs/INICIO_V5.md` e `docs/MANUAL_TECNICO.md`.
- **Calibração da bitola (`DIST_RODAS_MM`):** no teste `⟳ Pivô 360`, a IMU marcou `+366.6°` (confirmado fisicamente ~365° no solo) enquanto a odometria marcou `341.8°`. `DIST_RODAS_MM` foi ajustada de `120.0f` para **`111.9f`** em `config.h`. No `⟳ Pivô 360` seguinte (após revisão da fiação), a divergência caiu de `+24.8°` para `+13.9°` (`yawReal +363.8°` vs `yawOdom 349.9°`).
- **Antecipação do pivô (`PIVO_ANTECIPACAO_GRAUS`):** ajustada de `3.7f` para **`5.7f`** em `config.h` para compensar os ~5–7° de inércia pós-corte observados.
- **Feedforward temporariamente revertido para curva média:** `pid_controller.h` voltou a chamar `curvaPWM_paraRPM` (curva média da V4) para isolar o comportamento das retas.
- **Bug crítico corrigido — feedback positivo na correção de rumo das retas (`firmware_robo2wd_v5.ino`):**
  - Linha 497 fazia `sync_corr += yawError * IMU_KP_YAW_RETA;` com `out1 -= sync_corr; out2 += sync_corr;`.
  - Como `yawError > 0` indica desvio para a esquerda (anti-horário), o `+=` reduzia o motor esquerdo (`out1`) e aumentava o direito (`out2`), **empurrando o robô ainda mais para a esquerda**.
  - Corrigido para `sync_corr -= yawError * IMU_KP_YAW_RETA;`.
- **Resultado do quadrado via WebSocket (`ws://robo.local:81/`) após correção (bateria baixa: 7.10–7.20 V sob carga):**
  - `yawAbs` (corte IMU): `399.94°` → **`357.66°`**
  - `yawReal` (IMU final): `424.68°` → **`377.34°`** (-47.34°)
  - `yawOdom` (final): `320.71°` → **`339.26°`** (+18.55°)
  - Divergência no corte: `79.23°` → **`18.40°`** (4,3× menor)
  - Pivôs: `90.58°`, `90.00°`, `89.00°`, `90.75°`
  - Retas: `RETA 1` `+51.82°` → **`+4.33°`**; `RETA 3` **`+2.32°`**; `RETA 4` **`+0.58°`**.
- **Pendência para o próximo ciclo:** recarregar a bateria LiPo 2S (100%) antes de novos testes, validar um quadrado completo com carga cheia e decidir se mantemos a curva média ou voltamos ao feedforward individual por motor. Atualizar os valores esperados dos testes nativos que dependem de `DIST_RODAS_MM` (`120.0f` → `111.9f`) e `PIVO_ANTECIPACAO_GRAUS` (`3.7f` → `5.7f`).

## 📄 Feedforward por motor e quadrado V5 (22/12/2026)

- **Compensação individual:** `pid_controller.h` passou a interpolar a curva PWM×RPM medida separadamente para M1/esquerdo e M2/direito. Cada PID recebe a curva do próprio motor; o controle de sincronismo por ticks permanece ativo. A curva individual foi medida para avanço; em ré o firmware ainda supõe simetria em torno do neutro.
- **Gravação:** firmware V5 compilado e gravado/verificado no ESP32 pela COM4 antes do ensaio em solo; cabo USB desconectado durante o movimento.
- **Quadrado pelo dashboard:** quatro retas e quatro pivôs concluídos (`CONCLUIDO`). O CSV `telemetria_1797984145443.csv` registra médias de reta por lado de 26,6–27,4 RPM em M1 e 26,9–27,7 RPM em M2; diferença média entre rodas de 0,2–0,4 RPM. PWM médio de M1 ficou 38–53 µs acima de M2, coerente com a compensação para curvas de motor distintas.
- **Pivôs:** médias de módulo de RPM por lado ficaram próximas (M1 7,3–8,2; M2 7,5–8,1 RPM), mas este resumo do ciclo não isola o efeito causal da nova curva.
- **Fechamento angular:** rumo real final +355,7° e rumo final por odometria +326,9°, diferença acumulada +28,7°. O teste sugere bom equilíbrio de RPM nas retas, mas não resolve a divergência IMU–odometria; não atribuí-la apenas à assimetria dos motores.
- **Ressalva da telemetria:** os agregados acima cobrem todos os registros `RETA`/`PIVO`, inclusive rampas e desaceleração; são médias descritivas, não apenas do regime estacionário. Não houve nova medição física independente do fechamento do quadrado.

## 📄 Atualizações Recentes (27/11/2026)

- **Diagnóstico da reta:** a reta isolada media 517–522 mm com alvo de 10.417 ticks (500 mm). O critério `atingiuMetaReta` cortava no alvo, mas o robô deslizava ~400 ticks (~20 mm) com os motores no neutro. Os encoders contavam corretamente — era inércia pós-corte, não erro de odometria.
- **Antecipação da reta (`RETA_ANTECIPACAO_MM = 20`):** `iniciarMovimentoReta()` passou a usar `distanciaMm - 20` como alvo de ticks e a rampa de desaceleração adotou o mesmo alvo. Reta isolada: 499,5/504,2 mm (erro +1,9 mm, antes +19,5 mm).
- **Pivô — alavanca certa:** `VELOCIDADE_GIRO_RPM` 25 → 20 mais `VELOCIDADE_MIN_PIVO_RPM = 12` (piso da rampa do pivô, separado do `VELOCIDADE_MIN_RPM = 20` das retas). Com 20/20 a rampa final ficou plana e não desacelerava. Reduzir `PIVO_ANTECIPACAO_GRAUS` foi descartado: o próprio `config.h` documenta que 0,7° resulta em giro real ~95°.
- **Resultado:** 4 pivôs de 91,85° → 90,77° (inércia 6,7° → 5,5°). Quadrado: 1ª rodada lados 496,5 mm / pivôs 89,75° / fechamento 2,8 mm; 2ª rodada lados 499,6 mm / pivôs 90,56° / fechamento 17,6 mm. A variação de fechamento acompanha o bias do giroscópio no boot (−0,020 a −0,010 °/s).
- **Efeito acoplado:** reduzir o alvo da reta reduziu a energia de entrada no pivô seguinte, cortando a inércia do giro — por isso a antecipação do pivô não precisou mudar.
- **Documentação:** README, FSD, Manual Técnico, Diário e TODO atualizados; lições registradas no skill `esp32-robot-bringup`.

## 📄 Atualizações Recentes (19/11/2026)

- **`yawReal` (rumo real):** `g_yawAbs + g_inerciaTotal` — cortes + inércia de **todos** os pivôs (Etapa 25).
- **Mapa 2D:** rastro passa a usar o rumo real; antes usava `yawAbs` e saía torto ~5° por pivô.
- **Pivô recalibrado:** `VELOCIDADE_GIRO_RPM` 25 RPM e `PIVO_ANTECIPACAO_GRAUS` 5,7°.
- **Diagnóstico:** `g_yawOdom`, `diverg`, `gyroBias` com autoteste no boot; comandos `reta` (`t`) e `pivô` (`g`).
- **Resultado no solo:** fechamento de 7,8–8,7 mm; pivôs 88,2–90,7°; mapa fechando em ~7 mm.
- **Documentação:** README, FSD, Manual, TODO e Diário atualizados para os valores vigentes.
- **Revisão de engenharia (19/11/2026):** auditoria completa de código × documentação em `docs/REVISAO_ENGENHARIA.md` — 4 defeitos de alta severidade (stop via WebSocket descartado, dump remoto truncado, dump serial acima do WDT, reancoragem duplicada 6×) e plano de melhorias em P1/P2/P3.
- **Monitor de bateria (19/11/2026):** divisor R1=100k/R2=47k + 100 nF montado no GPIO 34; ganho real 0,00273 V/ADC; limiares 7,0/6,6 V; corte em `ESTADO_EMERGENCIA`; telemetria `vbat`; calibração persistida na NVS.
- **Particionamento da flash (23/11/2026):** esquema sob medida em `firmware_robo2wd_v4/partitions.csv`. Depois de duas iterações, decidido o **slot único + SPIFFS mínima**: app 3,75 MB (folga ~2,6 MB), SPIFFS 64 KB, coredump 64 KB e 64 KB livres. Contrapartida assumida: sem slot de rollback, a recuperação de uma imagem defeituosa é só via cabo USB.

## 📄 Atualizações Recentes (16/11/2026)

- **Feedforward por velocidade:** curva PWM×RPM medida em bancada, corrigida por `CURVA_FATOR_CARGA = 0.80`; `PID_KI = 1.5`. Pico em solo: 58,4 RPM.
- **Pivô calibrado:** `PIVO_ANTECIPACAO_GRAUS = 0.7°` (corte 89,3°), resultado 90,29° ± 0,54°.
- **Gravador em RAM:** 2000 amostras a 20 Hz com dump por Serial ou WebSocket — permite testar no solo sem cabo.
- **Correção de concorrência:** comandos remotos centralizados (a flag `_newCommand` era consumida por blocos concorrentes).
- **`diag_motor_curve` com Wi-Fi** e ferramentas de captura de dump em `robo_monitor/`.

## 📄 Atualizações Recentes (13/11/2026)

- **Firmware:** odometria recalibrada para roda de 66 mm (10.417 ticks por reta); corte de pivô por delta real de yaw (`g_yawStartSeg`) com guarda de 200 ticks e tolerância de 0,5° (89,5°); K_SYNC=0.15, IMU_KP_YAW_RETA=2.0; PWM clamp ±50 µs; giro pivô 35 RPM.
- **Dashboard:** quadrado ideal usando coordenadas reais (500 mm); rastro real em verde com odometria cumulativa; indicador de pose (X, Y, θ) numérico; seta de direção corrigida.
- **Documentação:** README atualizado com resumo das mudanças.

## Atualizacoes Recentes (30/12/2026)

- **Item 9 do plano de medio prazo (telemetria/comandos):** criada a `FilaComandos` (`fila_comandos.h`) compartilhada por WebSocket e ESP-NOW, com STOP em flag dedicada que limpa os comandos anteriores; o slot unico `_newCommand`/`_lastCmd` foi removido. O dump remoto agora e' enfileirado linha a linha pelo `loop()` e transmitido pela tarefa de rede (WebSocket ou ESP-NOW), sem acesso ao socket fora dela. Adicionados limite de 3 clientes WS, contadores de descartes/truncamentos/recusas e pico de pilha da tarefa (relatorio a cada 60 s no Serial). Novo teste nativo `test_fila_comandos.cpp`; testes Python ajustados.
- **Compilacao (core 3.1.2):** 1.164.416 B de flash (88%), 124.552 B de RAM (38%). A DRAM ficou no limite: `CMD_PARAM_MAX` foi mantido em 24 B, a fila de dump usa profundidade 2 (heap) e o buffer de linha do dump passou para a pilha do `loop()`.

- **Gravacao e validacao de bancada (30/12/2026):** firmware gravado pela COM4 (ESP32-D0WD-V3, MAC `34:94:54:f0:4e:cc`; 1.164.544 B) e boot conferido pelo Serial (IMU BMI160, Wi-Fi em `192.168.0.103`, HTTP/WS ativos). Com o cabo removido, os testes via WebSocket validaram: limite de 3 clientes (com o dashboard aberto no Chrome, 2 conexoes extras aceitas e a 3a recusada); rajada `start`+`stop` (parada imediata, sem `start` residual); `start` -> movimento -> `stop` remoto; dump completo com marcadores `[SEG]`/cabecalho/`[REC] Dump concluido.`; recusa de `start` e de `dump` duplicado durante o despejo; `start`/`stop` aceitos apos o termino.
- **Quadrado completo via WebSocket (30/12/2026, bateria 7,90-8,09 V):** `CONCLUIDO` em 21,65 s (415 pacotes de telemetria). Retas: 499,2 / 500,5 / 499,8 / 499,5 mm (alvo 500 mm), com desvio de rumo de -1,70 / -1,30 / -4,60 / -2,90 graus. Pivos: 90,0 / 90,8 / 91,1 / 89,4 graus (alvo 90 graus). Rumo final `yawReal = 350,8 graus` (erro -9,2 graus vs 360), `yawOdom = 356,9 graus`, `yawAbs = 334,3 graus`, divergencia final -22,6 graus; fechamento estimado pelos vetores das retas ~54,5 mm. Dump: 413 linhas `REC` (18 colunas, com `yawReal`) + 8 linhas `SEG` (status 0). Logs em `robo_monitor/logs/quadrado_20261230_181204/`.
- **Testes:** 5 suites nativas (cinematica 17, pivo 17, fusao 16, gravador e fila de comandos) e 34 testes Python (1 skip), todos verdes. Proximo passo do plano de medio prazo: item 5 (missoes parametrizaveis); pendente apenas validar dump via ESP-NOW e queda do AP.
- **Validacao ESP-NOW (30/12/2026, gateway na COM5):** corrigidos tres problemas encontrados na primeira bancada. (1) **Telemetria truncada:** o JSON ESP-NOW passava de 250 B e `EspNowLink::sendTelemetry()` cortava em 249 B, gerando JSON invalido e CSV do gateway so com cabecalho; o firmware agora usa formato completo (com `yawReal`/`vbat`) e fallback reduzido (todos os campos do CSV) se passar de 249 B, e o enlace recusa payload invalido em vez de truncar. (2) **Comandos perdidos:** o gateway enviava broadcast sem ACK e o modem sleep do Wi-Fi do robo (associado ao AP) descartava pacotes; o robo passou a usar `WIFI_PS_NONE` e o gateway aprende o MAC do robo pela telemetria, envia em unicast com ACK, reenvia ate 5 vezes (120 ms) e ainda varre os canais 1..13 automaticamente (o AP trocou de canal entre 10 e 11), travando no canal em que recebe telemetria. O gateway tambem ganhou mutex na Serial (linhas `TELEM:`/`DBG:` nao se misturam mais). (3) **`gateway_espnow.py`:** reconhece `REC`/`SEG`/marcadores, salva o dump em `<csv>_dump.txt` (reproduzivel com `robo_ws_logger.py --replay`), nao duplica mais as linhas `REC` e aceita os comandos `reta`/`retare`/`pivo`/`pivo360`/`pivo360r`/`vbat`. Firmware do robo regravado pela COM4 (1.164.660 B flash / 124.552 B RAM) e gateway pela COM5 (896.024 B). Resultado: 5/5 ciclos `start`/`stop` via gateway (todos pararam), rajada `start`+`stop` terminou em `CONCLUIDO`, telemetria JSON 27/27 valida gravada no CSV (17 colunas), dump via ESP-NOW com 13 `REC` + 1 `SEG` + marcadores, CSV e replay conferidos. Testes: 5 suites nativas e 38 testes Python (1 skip), todos verdes. Logs em `robo_monitor/logs/espnow_gateway_20261230/`; pendente apenas queda/reconexao do AP em campo.
- **Quadrado completo via ESP-NOW (30/12/2026, gateway COM5, sem cabo no robo):** `CONCLUIDO` em 20,98 s (telemetria `RETA`->`CONCLUIDO`), sem `EMERGENCIA`/`FALHA`; transicoes `RETA/PIVO` x4 e `CONCLUIDO`. Retas: `499,3 / 499,6 / 500,6 / 498,8 mm` (erro maximo 1,2 mm vs 500). Pivos: `90,5 / 90,2 / 90,6 / 90,8 graus` (erro 0,2-0,8 graus vs 90). Rumo: `yawReal final = 353,18 graus` (erro -6,82 graus vs 360), `yawOdom = 349,51`, `yawAbs = 334,81`, divergencia final -14,70 graus; derivas nas retas `-1,3 / -0,2 / -6,5 / -0,9 graus` (principal anomalia na reta 3). Fechamento estimado: 53,7 mm pela soma vetorial com rumos no inicio das retas (mesma metodologia do quadrado WS anterior) e 77,3 mm integrando os `REC` das retas; caminho das retas 1998,2 mm. Bateria 7,47-7,64 V (final 7,60 V; SEG 7,58-7,62 V). Dump via ESP-NOW: 399 linhas (388 `REC` de 17 colunas + 8 `SEG` status 0 + 3 marcadores) em 42,07 s (~105 ms/linha), `replay` gerou 388 amostras e 8 resumos; telemetria JSON 303/303 valida. Observacao: a telemetria ESP-NOW chega a ~14,4 Hz efetivos em movimento (alvo 20 Hz) porque o robo transmite em broadcast sem ACK - 16 intervalos >150 ms, maximo 505 ms; comandos e dump usam unicast/ACK e nao foram afetados. Logs em `robo_monitor/logs/quadrado_espnow_20261230_185354/` (`analise.json`, `dump.txt`, `telemetry.jsonl`, `replay.csv`). Falta apenas queda/reconexao do AP em campo.

## Ajustes de precisao propostos em 30/12/2026 (implementacao por itens)

Itens da analise `ANALISE_DESVIOS_TRAJETORIA.md`, implementados um a um. Como o
robo nao estava conectado (nenhuma COM disponivel em 31/12/2026), as mudancas
de firmware foram compiladas e cobertas por testes nativos/Python; a validacao
no solo de cada item fica pendente de reconectar o robo.

### Item 1 - Fechar o rumo no ultimo pivo (360 graus)

- **Implementacao:** nova funcao `anguloAlvoFechamento()` em
  `robo_matematica.h` (normaliza o rumo para [0,360) e devolve quanto falta
  para 360, limitado a [5,180] graus) e flag `FECHAR_RUMO_ULTIMO_PIVO 1` em
  `config.h`. No quarto pivo do quadrado (quando `g_ladoAtual == QUADRADO_LADOS`),
  a FSM calcula o alvo a partir de `yawReal = yawGlobalAtivo() + g_inerciaTotal`
  em vez de usar `ANGULO_CURVA_GRAUS`; os tres primeiros pivos, o modo pivo
  unico e o pivo 360 continuam inalterados.
- **Testes:** 7 novos casos em `tests/native/test_pivo.cpp` (fixtures reais
  262,4/263,3 graus, normalizacao de negativos e >360, limites de 5 e 180
  graus). 5 suites nativas e 38 testes Python verdes (1 skip).
- **Compilacao (core 3.1.2):** 1.165.292 B de flash (88%), 124.552 B de RAM
  (38%).
- **Validacao no solo:** pendente (robo desconectado).

### Item 2 - Reforcar controle de rumo na reta

- **Implementacao:** `IMU_KP_YAW_RETA` aumentado de 2,0 para 4,0 e adicionado
  termo integral curto `IMU_KI_YAW_RETA = 0,5 us/(grau*s)`, com saturacao da
  contribuicao em `IMU_INT_CLAMP_US = 20 us` (anti-windup) e reset a cada
  segmento/reancoragem. Nova funcao `atualizarIntegralYaw()` em
  `robo_matematica.h`. O sinal `+=` do termo de yaw foi mantido.
- **Testes:** 5 novos casos em `tests/native/test_pivo.cpp` (acumulo, saturacao
  positiva/negativa e normalizacao em +-180). 5 suites nativas e testes Python
  verdes.
- **Compilacao (core 3.1.2):** 1.165.388 B de flash (88%), 124.560 B de RAM
  (38%).
- **Validacao no solo:** pendente (robo desconectado).

### Item 3 - Ativar e realimentar a fusao sensorial

- **Implementacao:** `FUSAO_SENSORIAL_ATIVA` alterado de 0 (modo sombra) para 1.
  O rumo global (`yawAbs`, `yawReal`, divergencia) passa a usar `g_yawFundido`.
  Na reta, o erro de rumo do controle (`yawError`) passa a ser a variacao do
  rumo fundido desde o inicio do segmento (`g_yawStartGlobal`), normalizada em
  +-180 graus, em vez do yaw local puro da IMU. Os pivos continuam parando pelo
  yaw local (criterio validado) e a inercia continua entrando em `yawReal` via
  `g_inerciaTotal`.
- **Testes:** novo caso Python de regressao estatica (flag ativa e uso de
  `g_yawStartGlobal`); 5 suites nativas e 39 testes Python verdes (1 skip).
- **Compilacao (core 3.1.2):** 1.165.504 B de flash (88%), 124.560 B de RAM
  (38%).
- **Validacao no solo:** pendente (robo desconectado).

### Item 4 - Reduzir a inercia do pivo

- **Implementacao:** `VELOCIDADE_GIRO_RPM` reduzido de 20,0 para 18,0 RPM em
  `config.h`. O piso da rampa (`VELOCIDADE_MIN_PIVO_RPM = 12,0`) e a
  antecipacao (`PIVO_ANTECIPACAO_GRAUS = 5,7`) foram mantidos; a recalibragem da
  antecipacao no chao fica pendente de teste com o robo.
- **Testes:** 5 suites nativas e 39 testes Python verdes (1 skip).
- **Compilacao (core 3.1.2):** 1.165.504 B de flash (88%), 124.560 B de RAM
  (38%).
- **Validacao no solo:** pendente (robo desconectado).

### Item 5 - Trim das rodas

- **Implementacao:** novos fatores `TRIM_RODA_M1 = 1,010` (+1% no RPM alvo da
  roda esquerda) e `TRIM_RODA_M2 = 1,000` em `config.h`, aplicados ao alvo da
  reta via `aplicarTrimRpm()` (`robo_matematica.h`). O trim e' multiplicativo,
  entao preserva o sentido em re e nao altera os pivos. Valor inicial derivado
  da assimetria observada (M1 atras em -36 a -179 ticks); calibrar em reta
  longa no chao.
- **Testes:** 3 novos casos em `tests/native/test_pivo.cpp`; teste Python de
  regressao atualizado para a nova expressao do alvo. 5 suites nativas e 39
  testes Python verdes (1 skip).
- **Compilacao (core 3.1.2):** 1.165.504 B de flash (88%), 124.560 B de RAM
  (38%).
- **Validacao no solo:** pendente (robo desconectado).

### Item 6 - Piso/cabos do lado 3

- **Acao de bancada (sem mudanca de firmware):** revisar o trecho do piso e a
  passagem dos cabos de alimentacao no terceiro lado, manter a bateria na mesma
  faixa de tensao (~7,9-8,1 V) entre corridas comparativas e repetir o quadrado.
  Pendente: exige o robo fisicamente disponivel.

### Item 7 - Telemetria ESP-NOW em unicast para o gateway

- **Implementacao:** `ESPNOW_GATEWAY_MAC` em `config.h` deixou de ser broadcast
  (`FF:FF:FF:FF:FF:FF`) e passou a ser o MAC do gateway da COM5
  (`3C:71:BF:9D:54:68`). O robo ja registra esse peer em `addPeerAfterChannel()`
  e envia a telemetria por `esp_now_send(_gatewayMac, ...)`; com unicast o
  driver passa a receber ACK e a taxa efetiva deve se aproximar do alvo de
  20 Hz. Se o gateway for regravado/outro ESP32, atualizar o MAC.
- **Testes:** novo caso Python de regressao estatica conferindo o MAC unicast;
  5 suites nativas e 40 testes Python verdes (1 skip).
- **Compilacao (core 3.1.2):** 1.165.504 B de flash (88%), 124.560 B de RAM
  (38%).
- **Validacao no solo:** pendente (robo e gateway desconectados).

### Situacao apos os itens 1-7 (31/12/2026)

- Todos os ajustes de firmware da analise foram implementados e compilam no
  core 3.1.2; o comportamento antigo de cada um pode ser restaurado pelas flags
  `FECHAR_RUMO_ULTIMO_PIVO`, `IMU_KP_YAW_RETA`/`IMU_KI_YAW_RETA`,
  `FUSAO_SENSORIAL_ATIVA`, `VELOCIDADE_GIRO_RPM`, `TRIM_RODA_M1/M2` e
  `ESPNOW_GATEWAY_MAC` em `config.h`.
- **Pendente de bancada:** gravar o firmware na COM4, validar reta isolada
  (itens 2, 3 e 5), pivo isolado/quadrado (itens 1, 3 e 4, recalibrando
  `PIVO_ANTECIPACAO_GRAUS` se necessario), revisar piso/cabos do lado 3 (item 6)
  e repetir o quadrado via ESP-NOW em unicast (item 7), atualizando a analise com
  os novos desvios.

### Validacao no solo apos os itens 1-7 (31/12/2026, WebSocket)

- **Gravacao:** firmware gravado pela COM4 (ESP32 MAC `34:94:54:f0:4e:cc`),
  hash verificado; robo solto do USB e quadrado executado via WebSocket.
- **Resultado:** `CONCLUIDO` em 22,57 s, bateria 7,53-7,57 V, todos os 8
  segmentos com status 0 (sem `EMERGENCIA`/`FALHA`).
- **Rumo final:** `yawReal = 360,10 graus` (erro +0,10 grau vs 360, contra
  -9,2 graus no quadrado WS anterior), `yawAbs = 341,76`, `yawOdom = 354,75`,
  divergencia final -12,99 graus. O 4o pivo mirou 96,1 graus e fechou a volta
  (item 1).
- **Retas:** comprimento 499,7 / 500,4 / 498,7 / 497,3 mm (aprox., pelos ticks
  com antecipacao) e derivas de rumo por reta -3,2 / -1,2 / -0,1 / -0,4 graus,
  sem a anomalia de -6,5 graus que existia no lado 3 (itens 2/3).
- **Pivos:** 1o-3o com giro real estimado 89,8 / 90,3 / 89,2 graus e inercias
  5,2 / 5,1 / 4,5 graus; 4o pivo com inercia 5,7 graus e giro 96,1 graus
  (fechamento intencional para 360). Inercia media 5,1 graus (antes 5,5 graus,
  item 4).
- **Dump:** 415 linhas `REC` + 8 `SEG` + marcador de conclusao, salvo em
  `robo_monitor/logs/quadrado_ws_20261231_135031/` (`telemetry.jsonl`,
  `dump.txt`).
- **Pendente:** item 7 (telemetria ESP-NOW unicast) nao foi validado porque o
  gateway nao estava conectado (COM5 ausente); validar em bancada junto com a
  revisao fisica do piso/cabos do lado 3 (item 6).

### Validacao do gateway / item 7 (31/12/2026, ESP-NOW unicast)

- **Gateway conectado na COM5:** MAC confirmado no boot
  `3C:71:BF:9D:54:68`, igual ao `ESPNOW_GATEWAY_MAC` gravado no robo (peer
  unicast registrado); robo aprendido pelo gateway em
  `34:94:54:F0:4E:CC`.
- **Enlace:** telemetria em unicast recebida no gateway, comandos `start` e
  `dump` entregues (um reenvio por "sem ACK" no dump, entregue na tentativa
  seguinte). Durante a recepcao ativa o intervalo mediano de telemetria em
  movimento foi de **50 ms (20 Hz)**; o gateway trocou de canal junto com o AP
  (11 -> 2) durante a corrida e a busca automatica retomou o enlace (houve uma
  lacuna de 7,8 s ate o reajuste).
- **Quadrado completo via ESP-NOW:** `CONCLUIDO` em 21,65 s, sem
  `EMERGENCIA`/`FALHA`, bateria 7,45-7,48 V. `yawReal = 360,26 graus` (erro
  +0,26 grau), `yawAbs = 342,42`, `yawOdom = 352,27`, divergencia -9,85 graus.
  Retas com derivas -0,4 / -1,2 / -1,0 / -1,0 graus; pivos 1-3 com giro real
  estimado 90,2 / 88,9 / 90,8 graus (inercias 5,8 / 4,6 / 5,4 graus) e 4o pivo
  fechando em 360,26 graus (inercia 5,8 graus). Dump: 404 linhas `REC` + 8
  `SEG` (todos status 0) + marcador de conclusao.
- **Logs:** `robo_monitor/logs/quadrado_espnow_20261231_135707/`
  (`telemetry.jsonl`, `dump.txt`, `gateway_serial.txt`).
- **Observacao:** o gateway nao precisa ser regravado; o item 7 esta validado.
  A lacuna de telemetria por troca de canal do AP e a pendencia conhecida de
  reconexao em campo.

### Item 6 - Quadrado em outro local (31/12/2026 ~14:04)

- **Objetivo:** verificar se a anomalia do lado 3 (deriva de -6,5 graus em
  30/12/2026) era do piso/cabos ou do robo, repetindo o quadrado em outro local.
- **Resultado:** `CONCLUIDO` em ~20,3 s (8 segmentos, todos status 0), bateria
  7,39-7,43 V. `yawReal = 360,50 graus` (erro +0,50 grau), `yawAbs = 343,40`,
  `yawOdom = 358,30`, divergencia final -14,90 graus. Derivas nas retas:
  -1,5 / -2,0 / -1,3 / -0,8 graus; o lado 3 nao se destacou (mesma faixa dos
  demais). Pivos 1-3 com giro real estimado 90,5 / 91,0 / 90,4 graus
  (inercias 5,9 / 5,8 / 6,0 graus) e 4o pivo com giro intencional de 95,0 graus
  fechando em 360,5 graus (inercia 5,2 graus). Dump com 464 `REC` + 8 `SEG`.
- **Conclusao:** o comportamento permaneceu normal em outro local e a anomalia
  do lado 3 nao se reproduziu; nao ha evidencia de defeito especifico do robo
  no lado 3. A hipotese mais provavel para o evento de 30/12 e uma perturbacao
  pontual de piso/cabo/aderencia (a bateria mais baixa, ~7,4 V, tambem nao
  reproduziu o problema). Manter a revisao visual de cabos/piso como
  preventiva e reavaliar se a anomalia voltar.
- **Logs:** `robo_monitor/logs/quadrado_ws_20261231_1404/dump.txt`.

### Repeticao do quadrado (31/12/2026 ~14:08, WebSocket)

- **Resultado:** `CONCLUIDO` em ~21,2 s, 8 segmentos status 0, bateria 7,37-7,38 V.
  `yawReal = 361,18 graus` (erro +1,18 grau), `yawAbs = 347,20`,
  `yawOdom = 345,70`, divergencia final +1,50 graus. Dump: 413 `REC` + 8 `SEG`.
- **Retas:** comprimentos ~499-500 mm; derivas de rumo -1,7 / -1,4 / -1,1 /
  **+5,7 graus** na reta 4. Na reta 4 a roda esquerda (M1) ficou atras da
  direita em ~365 ticks no fim (contra ~60-75 ticks nas retas normais), com
  IMU lendo +7 graus e odometria -7 graus durante o trecho: assinatura de
  perturbacao mecanica/patinacao pontual no lado 4. O 4o pivo compensou e
  fechou em 361,2 graus.
- **Pivos:** 1-3 com giro real estimado 90,7 / 89,3 / 89,5 graus (inercias
  5,0 / 4,7 / 4,6 graus); 4o pivo com 90,8 graus (inercia 5,2 graus).
- **Leitura:** a anomalia nao e' fixa do lado 3 nem do robo; ela apareceu uma
  vez no lado 3 (30/12) e agora no lado 4, sempre associada a uma diferenca
  grande de ticks entre rodas (perda de aderencia/obstaculo/cabo). Reforca a
  hipotese de perturbacao fisica pontual no piso/cabos; revisar cabos e
  verificar se ha pontos de atrito no trajeto.
- **Logs:** `robo_monitor/logs/quadrado_ws_20261231_140806/`.

### Quadrado com carga adicional em outra posicao (31/12/2026 ~14:11, WebSocket)

- **Condicao:** robo reposicionado no solo e com carga aumentando o peso.
- **Resultado:** `CONCLUIDO` em ~34,5 s (contra ~21 s sem carga), 8 segmentos
  status 0, bateria 7,30-7,37 V. `yawReal = 359,10 graus` (erro -0,90 grau),
  `yawAbs = 352,30`, `yawOdom = 385,50`, divergencia -33,20 graus. Dump: 457
  `REC` + 8 `SEG`.
- **Retas:** derivas -0,1 / -2,3 / -1,2 / -2,1 graus (sem anomalia pontual
  grande); ticks M1-M2 no fim das retas -69 / -175 / -101 / -55.
- **Pivos:** inercias menores com o peso (2,9 / 2,3 / 3,5 / 3,8 graus) e giros
  reais dos pivos 1-3 de 87,3 / 87,4 / 88,0 graus (~2-3 graus aquem de 90); o
  4o pivo fechou em 359,1 graus. O aumento de peso reduziu a inercia do pivo,
  entao a antecipacao atual de 5,7 graus passou a cortar cedo demais; se a carga
  for permanente, recalibrar `PIVO_ANTECIPACAO_GRAUS` para ~3-3,5 graus.
- **Leitura:** o fechamento continuou bom (359,1 graus) sem perturbacao grande
  numa reta especifica; a carga aumentou a duracao e a divergencia de odometria
  (patinagem), mas o controle por IMU/fusao manteve o rumo. Logs em
  `robo_monitor/logs/quadrado_ws_20261231_141107/`.

### Quadrado sem carga apos testes com carga (31/12/2026 ~14:21, WebSocket)

- **Resultado:** `CONCLUIDO` em ~20,7 s, 8 segmentos status 0, bateria
  7,23-7,30 V. `yawReal = 360,42 graus` (erro +0,42 grau), `yawAbs = 345,72`,
  `yawOdom = 352,88`, divergencia -7,20 graus. Dump: 404 `REC` + 8 `SEG`.
- **Retas:** derivas -2,0 / -1,3 / -1,6 / -1,2 graus; ticks M1-M2 no fim das
  retas -81 / -89 / -117 / -83 (media ~-92, ~-0,9%, ainda M1 atras).
- **Pivos 1-3:** giros reais estimados 90,2 / 90,1 / 89,7 graus, inercias
  4,9 / 5,0 / 4,9 graus; 4o pivo fechou em 360,4 graus (inercia 5,7 graus).
- **Avaliacao de calibracao sem carga:**
  - `PIVO_ANTECIPACAO_GRAUS = 5,7` esta adequada sem carga (pivos 1-3 dentro de
    0,3 grau de 90). Nao alterar; a antecipacao menor (~3-3,5 graus) so se a
    carga adicional for permanente.
  - `TRIM_RODA_M1 = 1,010`: a roda esquerda ainda termina ~92 ticks atras em
    media; um ajuste fino para ~1,015-1,020 e possivel, mas o ganho e' pequeno
    e deve ser calibrado em reta isolada longa.
  - Bateria em 7,23-7,30 V (mais baixa que os testes anteriores): recarregar
    antes de comparacoes finas; a compensacao de tensao esta ativa.
  - Demais parametros (fusao, integral de rumo, fechamento do 4o pivo)
    aparentam estar adequados; nenhuma outra calibracao e' necessaria.
- **Logs:** `robo_monitor/logs/quadrado_ws_20261231_142100/`.

### Versao 6: missoes parametrizaveis e dashboard reestruturado (31/12/2026 - 01/01/2027)

- **Estrutura:** a V5 homologada foi preservada em `legacy/firmware_robo2wd_v5/`
  e o desenvolvimento ativo passou para `firmware_robo2wd_v6/`, mantendo o core
  obrigatorio `esp32:esp32@3.1.2`.
- **Firmware V6 (item 5):** `missao.h` com 1 a 16 segmentos (`R` 50-2000 mm,
  `P` 1-360 graus, sentido +1/-1), missoes parametrizaveis com comandos
  `missao_default`/`missao_limpar`/`missao_add`/`missao_run`/`missao_get`
  (ACK e paginacao), FSM generalizada, diagnosticos como missao temporaria,
  `REC_SEG_MAX = 16` e `REC_MAX_SAMPLES = 1640` para caber em `.dram0.bss`.
  Missao padrao mantem o quadrado da V5 com `FECHAR_360` no ultimo pivo.
- **Dashboard V6:** dois mapas lado a lado (trajeto predefinido com 5 presets
  e mapa de waypoints em -500..+500 mm), apenas o mapa ativo com rastro/robo,
  START predefinido + START missao + STOP unico, envio sequenciado por ACK,
  editor texto/waypoints sincronizado com importacao `.txt`, pivo final
  opcional, diagnosticos no ultimo mapa ativo sem ideal e card separado de
  diagnostico/posicao. O rastro usa `yawReal` relativo ao yaw capturado no
  inicio da execucao.
- **Verificacao automatica:** 48 testes Python verdes (sem skips), 6 suites
  nativas verdes e compilacao `esp32:esp32@3.1.2` com 1.195.208 B de flash
  (91%) e 124.496 B de RAM (37%).
- **Gravacao e testes (01/01/2027):** firmware gravado na COM4; boot verificado
  (IMU BMI160 bias +0,013 graus/s, Wi-Fi 192.168.0.103, HTTP/WS ativos, ESC
  armado, missao padrao de 8 segmentos). O dashboard novo foi confirmado via
  HTTP. O operador realizou varios testes de campo no robo e relatou que tudo
  funcionou como esperado; novos testes conjuntos serao feitos no futuro.
