# Planejamento inicial — itens 5 a 9 (médio prazo)

> Documento de consulta gerado em 30/12/2026 a partir do código atual
> (`firmware_robo2wd_v5/`, `robo_monitor/`, `tests/`) e do documento
> `ANALISE_ESTADO_E_DESDOBRAMENTOS.md`. É um plano de trabalho: não altera
> firmware nem parâmetros.

Duas correções ao documento de análise que mudam o escopo, encontradas ao reler o código:

- **Item 9 foi concluído em 30/12/2026.** Na leitura inicial, a telemetria WS já usava fila (`_filaTelem`, 8 pacotes) + tarefa dedicada no core 0 (`taskTelem`), com mutex, mas o **caminho do dump** ainda chamava `sendRaw`/`espnow.sendTelemetry` de dentro do `loop()` sem mutex e o **canal de comandos** era um slot único (`_newCommand`/`_lastCmd`). Esses dois pontos e os limites/métricas foram implementados e validados em bancada (ver status do item 9 abaixo).
- **O item 6 já tem infraestrutura de NVS.** `battery_monitor.h` usa `Preferences` para calibração do ADC; o padrão pode ser reaproveitado.

Princípio geral para todos: mudanças só em `firmware_robo2wd_v5/`, **comportamento padrão idêntico ao validado** (missão default = quadrado, calibração default = macros atuais), um parâmetro por experimento, testes nativos/Python a cada etapa e atualização de `DIARIO_ENGENHARIA.md`, `INICIO_V5.md`, `TODO.md` e `PLANO_MELHORIAS_TESTES_MOVIMENTO_V5.md` ao fim de cada uma.

| # | Item | Esforço | Risco | Depende de |
|---|---|---|---|---|
| 9 | Endurecer telemetria e comandos | 2–3 sessões | Baixo | — |
| 5 | Missões parametrizáveis | 4–6 sessões | Médio (regressão do quadrado) | 9 (fila de comandos) |
| 6 | Calibração persistente + auto-calibração | 5–7 sessões | Médio (refactor de macros) | 5 (runner), 9 (`calib set`) |
| 7 | Compensação de carga/envelhecimento | 3–5 sessões | Médio (confundidores) | 9 (dados), 6 (parâmetros em NVS) |
| 8 | Trajetória contínua | 3–5 semanas | Alto (arquitetura) | 5, 6, 7 |

Ordem recomendada: **9 → 5 → 6 → 7 → 8**. O 9 é fundação para os comandos longos do 5 e do 6 e para dados confiáveis do 7; o 8 só faz sentido depois que escala/bitola estiverem fechadas.

---

## Item 9 — Endurecer a telemetria e o canal de comandos

> **Status (30/12/2026): implementado no firmware.** Entraram a `FilaComandos`
> (`firmware_robo2wd_v5/fila_comandos.h`) com STOP prioritário, a fila de dump
> drenada pela tarefa de rede, o limite `MAX_WS_CLIENTS = 3`, os contadores de
> diagnóstico e os testes `tests/native/test_fila_comandos.cpp`. O dump remoto
> agora é enfileirado linha a linha pelo `loop()` e transmitido pela tarefa de
> rede. Compilação: 1.164.416 B de flash, 124.552 B de RAM. Validado em bancada
> via WebSocket em 30/12/2026: limite de 3 clientes (com o dashboard aberto,
> 2 conexões extras aceitas e a 3ª recusada), rajada START+STOP (parada
> imediata, sem START residual), dump completo pelo WebSocket com marcadores
> `[SEG]`/`SEG`/`[REC] Dump concluido.` e 31 linhas `REC` (prefixo + 17 colunas),
> recusa de START e de dump duplicado durante o dump, e START/STOP aceitos
> após o término. Quadrado completo validado via WebSocket no mesmo dia:
> `CONCLUIDO` em 21,65 s, 4 retas de 499,2–500,5 mm, pivôs de 89,4°–91,1°,
> rumo final `yawReal = 350,8°` (erro −9,2°) e dump com 413 `REC` + 8 `SEG`.
> Em 30/12/2026 o ESP-NOW também foi validado em bancada (gateway COM5): comandos em unicast com ACK (5/5 `start`/`stop`), telemetria JSON válida em CSV, dump completo com `SEG` e replay, busca automática de canal no gateway e `WIFI_PS_NONE` no robô. O quadrado completo via ESP-NOW terminou em `CONCLUIDO` em 20,98 s (retas 499,3–500,6 mm, pivôs 90,2°–90,8°, `yawReal` final 353,18°, dump 388 `REC` + 8 `SEG` em 42,07 s). Falta apenas a queda/reconexão do AP em campo; o próximo item é o 5.

**Objetivo:** um único dono do WebSocket/ESP-NOW (a tarefa de rede), comandos sem perda/sobrescrita e visibilidade de gargalos.

### 9.1 Dump fora do laço de controle

- **Problema:** em `firmware_robo2wd_v5.ino` (linhas ~1043–1095) o `loop()` chama `wirelessTelem.sendRaw()` → `_ws.broadcastTXT()` **sem o `_mutexRede`**, concorrendo com `sendTelemetry()` na tarefa de rede, e chama `espnow.sendTelemetry()` direto do laço. O `DUMP_WS_POR_LOTE`/`DUMP_ESPNOW_POR_LOTE` bloqueiam o controle a cada intervalo.
- **Ações:**
  1. Criar fila `_filaDump` de linhas (`char[DUMP_LINE_MAX]`, profundidade 4–8, ~1 KB de RAM) em `wifi_telemetry.h`.
  2. O `loop()` só formata e enfileira (`xQueueSend(..., 0)`); se cheia, tenta no próximo ciclo. A tarefa de rede drena e transmite via WS e/ou ESP-NOW (o hook ESP-NOW passa a consumir a mesma fila).
  3. `sendRaw()` passa a exigir o mutex e só pode ser chamado pela tarefa de rede.
  4. Enquanto houver dump pendente, recusar novo `start` (evita o gravador ser limpo no meio do despejo) — ou tirar um snapshot de `_dumpTotal`.
- **Testes:** extrair o anel de dump para header puro testável (overflow, ordem, conclusão); medir `lm` (maior intervalo do laço) durante dump de 1700 amostras: alvo ≤ 12 ms, como hoje sem dump.

### 9.2 Fila de comandos com prioridade para STOP

- **Problema:** `_newCommand` + `_lastCmd` é slot único; dois comandos rápidos se sobrescrevem e `hasNewCommand()` zera a flag antes de `getLastCommand()` ser lido. `espnow.hasCommand()` tem o mesmo desenho.
- **Ações:**
  1. `struct Comando { char tipo; uint8_t canal; char param[32]; }` + fila FreeRTOS de profundidade 8, produzida pelos callbacks WS e ESP-NOW e consumida no único ponto de dispatch do `loop()`.
  2. **STOP com caminho reservado:** flag dedicada `volatile bool _stopPendente`, verificada antes da fila, para nunca ser descartado por fila cheia.
  3. Manter a semântica de `canal` para o dump responder pelo canal que pediu.
  4. Extrair a lógica da fila para header testável nativamente (ordem, overflow, prioridade do STOP, parâmetro).
- **Testes:** nativo (fila), Python (dashboard JS inalterado), solo: rajada `start`+`stop` via WS e via ESP-NOW → para em ≤ 1 iteração do laço.

### 9.3 Limites, métricas e robustez

- **Limite de clientes WS** (`MAX_WS_CLIENTS = 3`), recusando/logando excedentes; hoje `_clientCount` é ilimitado e cada cliente multiplica o custo do broadcast.
- **Contador de pacotes descartados** na fila de telemetria (`qDrop`), tamanho máximo da fila e high-water mark da pilha da `taskTelem` (`uxTaskGetStackHighWaterMark`, stack atual 4096) — publicar no Serial a cada 60 s e opcionalmente no JSON.
- **Truncamento do JSON:** hoje, se `serializeJson` encher os 512 bytes, o pacote é descartado em silêncio. Adicionar contador `jsonTrunc` e um teste Python que estime o pior caso do formato a partir do código (ou validar em runtime).
- **Reconexão Wi-Fi:** revisar se `WiFi.reconnect()` no laço é assíncrono no core 3.1.2 e se o servidor WS/HTTP volta a aceitar clientes após queda; teste de bancada desligando o AP.
- **Logger:** tratar resumo ausente/atrasado no `_segmentos.csv`, política de flush e reconexão.

**Critério de saída:** dump não bloqueia o laço (≤ 12 ms), nenhum acesso ao WS fora da tarefa de rede, STOP garantido em rajada, contadores visíveis, CI verde.

---

## Item 5 — Missões parametrizáveis

**Objetivo:** trocar o quadrado fixo por uma lista de segmentos enviada pelo dashboard/logger, mantendo o quadrado como missão default.

### 5.1 Modelo e parser (novo `missao.h`, puro C++)

```cpp
struct MissaoSeg { uint8_t tipo; /*0=reta,1=pivo*/ float valor; /*mm ou graus*/ int8_t sentido; uint8_t flags; float rpm; /*0=default*/ };
struct Missao { uint8_t n; MissaoSeg seg[16]; };
```

- `MAX_MISSAO_SEG = 16` (~256 B de RAM; hoje há folga: 38% de RAM).
- Funções puras: `missaoDefault()` (4× reta 500 + pivô 90, idêntica ao comportamento atual), `missaoLimpar`, `missaoAdicionar`, `missaoValidar` (faixas: reta 50–2000 mm, pivô 1–360°, rpm dentro dos limites), `missaoSerializar/Desserializar` (para NVS).
- `flags`/`rpm` reservados para overrides por segmento (fase 2); na fase 1 ficam zerados.

### 5.2 Comandos (reaproveitando a fila do item 9)

- Texto, uma linha por comando (cabe no payload de 250 B do ESP-NOW):
  - `missao_limpar`
  - `missao_add r 500 1 [rpm]` / `missao_add p 90 -1`
  - `missao_run` (troca a missão ativa e inicia do estado `AGUARDO`/`CONCLUIDO`)
  - `missao_get` (devolve JSON com a missão ativa, para conferência no dashboard/logger)
- Staging separado da missão ativa: `missao_add` só altera o rascunho; `missao_run` valida e ativa. `reset` mantém a missão ativa e volta ao segmento 1. `missao_run` durante execução é rejeitado (log).

### 5.3 FSM

- Generalizar `g_ladoAtual`/`QUADRADO_LADOS` para `g_segAtual`/`missao.n`; cada segmento chama os já existentes `iniciarMovimentoReta(mm, sentido)` e `iniciarMovimentoCurva(angulo, sentido)`.
- Extrair para `robo_matematica.h`/`missao.h` helpers testáveis: `tipoSegmentoAtual()`, `proximoSegmento()`, `missaoConcluida()`.
- `g_modoRetaUnica`/`g_modoPivoUnico` podem virar missões de 1 segmento geradas internamente (reduz código morto), mas só depois de a regressão do quadrado passar.
- Telemetria: `sd` = índice atual, `of` = `missao.n` (já existem no JSON); `rotularSegmento()` no dashboard passa a usar `of` em vez de 4 fixo.

### 5.4 Gravador e ferramentas

- `REC_SEG_MAX`: 8 → 16 (ring já trata overflow). Manter o nome da coluna `lado` no CSV (compatibilidade com replay/testes) e documentar que significa "índice do segmento".
- Logger Python e `--replay` já são genéricos sobre `lado`/15 colunas — só adicionar teste com N ≠ 4 e N = 16.
- NVS opcional: salvar a missão ativa no namespace `"missao"` para sobreviver a reset.

### 5.5 Dashboard

- Área de texto para a missão (uma linha por segmento: `R 500`, `P 90`, `P -90`, `R -500`), botões **Enviar** (`missao_limpar` + `missao_add`…), **Executar** (`missao_run`) e **Ler** (`missao_get`), com validação no JS antes de enviar.
- Teste Node (como `test_dashboard.py`) para o parser do textarea e para `rotularSegmento` com `of` variável.

### 5.6 Validação e critério de saída

- Regressão obrigatória: boot + `start` sem missão enviada → 4 segmentos, `yawReal` e pivôs estatisticamente iguais ao baseline atual (mesmo firmware, 3 quadrados).
- Missão `R 500, P 90, R 500` → 3 segmentos em `*_segmentos.csv`, `CONCLUIDO`; missão inválida rejeitada sem mover; missão via ESP-NOW funciona; `missao_get` confere com o enviado.

**Riscos:** regressão no quadrado validado (mitigado por missão default idêntica e teste de regressão); tamanho do JSON de telemetria (não muda); dashboards/testes que assumem "4".

---

## Item 6 — Calibração persistente e auto-calibração

**Objetivo:** parâmetros calibrados sobrevivem a reboot e são rastreáveis nos logs; rotinas de ensaio produzem propostas de valores com estatística, sem gravar nada no robô automaticamente.

### 6.1 Parâmetros em NVS (fase 1, escopo controlado)

- **Não** converter todas as macros de `config.h` em runtime de uma vez. Começar por um conjunto pequeno, lido por funções acessoras, com os `#define` atuais como default:
  - `distRodasMm`, `retaAntecipacaoMm`, `pivoAntecipacaoGraus`, `curvaFatorCarga`, `vbatRefV`, `fatorVbatMin/Max`, `imuKpYawReta`, `kSync`.
- Novo `calibracao.h`: struct com `versao` + `crc`, `carregar()` (NVS namespace `"calib"`, padrão já usado pela bateria), `validar()` com faixas (ex.: bitola 90–140 mm, antecipação reta 0–50 mm, pivô 0–15°, fator carga 0.5–1.2), `salvar()`, `resetar()`, `hash()` (identificador curto da configuração efetiva).
- Substituir nos pontos de uso (`robo_matematica.h`, `pid_controller.h`, `.ino`) por `calib.distRodasMm()` etc., mantendo valores default idênticos. Cuidado com `static inline` em headers incluídos por testes nativos: manter construtores/defaults utilizáveis sem Arduino.
- **Comandos:** `calib` (lista), `calib get`, `calib set <chave> <valor>` (staging), `calib save` (grava na NVS), `calib reset`. `calib set` sem `save` vale só até o reboot — evita que um erro de digitação mude o robô permanentemente.
- **Rastreabilidade:** `calib hash` vai para a telemetria (1 campo) e o logger grava em `*_segmentos.csv` ou num `*_meta.json` da sessão junto com a versão do firmware. Sem isso, os protocolos das Etapas 1/2/5 não conseguem dizer qual configuração gerou cada CSV.
- **Testes nativos:** validação de faixas, CRC/versão (NVS corrompida → defaults), round-trip de serialização; testes existentes de cinemática continuam passando com os defaults.

### 6.2 Rotinas de auto-calibração (fase 2, análise offline)

Firmware só executa roteiros e registra; o cálculo fica no PC (`robo_monitor/calibrar.py`), auditável e testável com fixtures dos CSVs já existentes.

| Rotina | Execução no robô | Medição externa | Proposta calculada |
|---|---|---|---|
| `calib_reta` | N retas fixas ida e ré (via item 5) | distância no centro do eixo (trena/régua), planilha `medidas.csv` | `RETA_ANTECIPACAO_MM` a partir de `ticks_est − ticks_corte`; escala longitudinal por regressão `ticks_est × mm_medido` |
| `calib_pivo` | N pivôs 360° (ou 90°) nos dois sentidos | ângulo externo após parada total | `DIST_RODAS_MM = atual × yawOdom/yawReal` (ou por ticks); `PIVO_ANTECIPACAO_GRAUS` a partir de `yaw_est − yaw_corte` médio, separado por sentido |
| `calib_ff` | Cruzeiro em RPM fixo (ou varredura PWM em bancada, como o `diag_motor_curve`) | RPM médio em regime nos CSVs; curva em ré | `CURVA_FATOR_CARGA` efetivo e curva PWM×RPM em ré (hoje assume-se simetria) |

- `calibrar.py` lê `*_segmentos.csv` + `medidas.csv`, imprime medianas, dispersão, n, e as linhas `calib set ...` prontas para colar; gera relatório `.md`/`.json`. Nunca grava sozinho.
- **Testes Python:** alimentar com os datasets já existentes (10 pivôs de 360°, 5+5 retas) e conferir que as propostas batem com os cálculos manuais registrados no plano (ex.: 112,7 mm; 489/482 mm).

### 6.3 Critério de saída

- NVS sobrevive a reboot; valor inválido rejeitado; NVS corrompida cai nos defaults; `calib hash` aparece nos logs.
- `calibrar.py` reproduz as propostas conhecidas nos fixtures.
- Solo: aplicar uma proposta via `calib set`/`save`, rodar ≥ 5 repetições alternadas contra o baseline e mostrar redução de mediana sem piorar a outra métrica; registrar decisão no plano.

**Riscos:** o refactor de macros para acessores toca código quente — fazer por etapas com testes nativos a cada parâmetro; não misturar com o item 7.

---

## Item 7 — Compensação de carga e envelhecimento da bateria

**Objetivo:** compensar a tensão de forma que funcione sob carga real, sem cortes espúrios, com evidência estatística.

### 7.1 Medir antes de modelar

- Instrumentar: `fatorVbat` calculado e `vbat` no JSON de telemetria (o `vbat` já existe; `fatorVbat` não), mantendo o resumo de segmento com 15 colunas.
- Entender o acoplamento atual: `vbat` é média de 16 amostras a cada 500 ms e inclui o *sag* sob carga. Usar essa tensão no feedforward realimenta o controle com a própria corrente (em rampa, a tensão cai e o feedforward sobe). O teste de 29/12 (sem carga vs com carga) misturou aderência dos pneus com compensação — não isola nada.
- **A/B correto:** 5 execuções alternadas (on-off-on-off-on) com bateria baixa (≈7,0–7,2 V) e 5 com bateria cheia (≈8,2 V), mesmo piso e carga, medindo erro de RPM em regime, termo integral do PID, tempo de rampa, pivôs e fechamento.

### 7.2 Compensação de carga

- Reduzir a janela de leitura da bateria (ex.: 100–200 ms com média móvel) ou usar a última leitura disponível durante a rampa, com clamp atual [0,85; 1,15].
- Se os dados mostrarem erro sistemático em regime, avaliar modelo de 1ª ordem mais adequado ao motor DC: `PWM = neutro + a·(rpm_alvo/f_carga) + b·(1 − Vref/Vbat)` (o termo aditivo representa zona morta/atrito, que não escala com tensão). Ajustar `a`, `b` por regressão sobre os CSVs, com teste nativo da função.
- **Adaptação lenta de `CURVA_FATOR_CARGA`:** em vez de loop por amostra, um ajuste por segmento a partir do erro em regime (ou do termo integral), limitado a ±10% e salvo só se aprovado por A/B. Envelhecimento/desgaste é lento: ajuste lento é suficiente e seguro.
- **Proteção:** histerese/debounce no corte (`VBAT_LIMIAR_CORTE`): exigir 3 leituras consecutivas ou ~1 s abaixo do limiar, para não cortar em *sag* transitório de arranque; opcionalmente *derating* (limitar RPM de cruzeiro) na faixa 6,6–7,0 V em vez de só avisar/cortar. Recuperação continua exigindo `reset`.
- **Corrente:** sem sensor no hardware, o *sag* de tensão é o proxy; registrar monitoramento de corrente real como item de hardware futuro, não como parte deste item.

### 7.3 Critério de saída

- A/B alternado com bateria baixa mostra ganho em erro de RPM/integral sem piorar pivôs; em bateria cheia não há degradação (o clamp não deve atuar à toa).
- Nenhum corte espúrio em 10 partidas com bateria na faixa 6,7–7,0 V; corte real abaixo de 6,6 V em ≤ 1 s.
- Testes nativos de `calcularFatorVbat` estendidos (novo modelo, histerese, `vbat` inválido) e Python de análise sobre CSV.

**Riscos:** confundidores (piso, carga, aquecimento) — mitigados pelo desenho alternado e pelo registro de `vbat`/temperatura ambiente no protocolo.

---

## Item 8 — Controle de trajetória contínua (Pure Pursuit/Stanley)

**Objetivo:** substituir a alternância discreta RETA/PIVO por seguimento contínuo de caminho com curvas suaves, mantendo o modo discreto como referência e ferramenta de calibração. É o item de maior valor e maior custo; só começa depois de 5, 6 e 7.

### 8.1 Fase 0 — Decisão de escopo

- Primeiro alvo concreto: **quadrado com cantos arredondados** (raio R configurável) comparado ao quadrado com pivô, ou polilinha de waypoints com raio por vértice. Recomendo começar pelo quadrado arredondado: é o mesmo percurso homologado, dá comparação A/B direta.
- Manter o modo discreto como default até haver evidência de ganho.

### 8.2 Fase 1 — Pose no firmware (`pose.h`, puro C++)

- Hoje a pose `(x, y, θ)` só existe no dashboard (JS, a partir da odometria). O firmware tem `g_yawOdom`, `g_odomSoma` e ticks, mas não integra `x, y`.
- Criar integrador de pose no firmware, a 50 Hz, usando deltas de ticks assinados e rumo (`yawReal`/IMU): `Δs = (Δticks1+Δticks2)/2 · MM_POR_PULSO`, `Δθ` do giroscópio, integração exata de arco (ou média de rumo). Publicar `x, y, theta` na telemetria.
- Testes nativos com trajetórias sintéticas (reta, arco, quadrado) e validação contra o mapa do dashboard e contra medição externa (fechamento físico).

### 8.3 Fase 2 — Gerador de trajetória (`trajetoria.h`)

- Caminho composto por primitivas: reta, arco (raio, ângulo, sentido). Parametrização por comprimento de arco com perfil trapezoidal (ou S-Curve, se o item 6/plano já tiver decidido) limitado por curvatura: `v_max(κ) = min(v_cruzeiro, sqrt(a_lat_max / |κ|))`.
- Saída por ciclo: `(x_ref, y_ref, θ_ref, v_ref, ω_ref)`. Tudo testável nativamente sem hardware.

### 8.4 Fase 3 — Controlador

- **Pure Pursuit:** `ω = 2·v·sin(α)/Ld`, com `Ld = clamp(k·v, Ld_min, Ld_max)` (faixa inicial 150–400 mm); alvo convertido em RPM por roda: `rpm_e = (v − ω·L/2)/…`, `rpm_d = (v + ω·L/2)/…`, entregues aos PIDs existentes (malha interna de velocidade mantém-se).
- **Conflito de malhas:** hoje a reta tem um P proporcional de rumo via IMU (`IMU_KP_YAW_RETA`) somado ao sincronismo. No modo contínuo, o rumo é fechado pelo Pure Pursuit — **não empilhar** as duas leis; desligar a correção de rumo da reta nesse modo e manter só o sincronismo de ticks.
- **Stanley** fica como alternativa só se o Pure Pursuit falhar em retas longas (erro lateral), o que é improvável em 500 mm.

### 8.5 Fase 4 — Integração na FSM e missão

- Novo tipo de missão/caminho (extensão do item 5: `missao_add caminho ...` ou tipo `arco`), novo subestado ou estado `EXECUTANDO_CONTINUA`. Segurança igual à atual: stall, bateria, WATCHDOG, STOP, limites de RPM/PWM.
- Critérios de parada: fim do comprimento de arco + tolerância de posição; fallback para o modo discreto se a IMU falhar (pose só por odometria é insuficiente para rumo).

### 8.6 Fase 5 — Validação

- A/B alternado, 5 execuções por modo: quadrado com pivô vs quadrado arredondado (R = 100, 150 mm). Métricas: tempo total, comprimento percorrido, erro de fechamento físico e do mapa, erro de rumo final, divergência IMU×odometria, RPM/PWM médios (desgaste), indícios de escorregamento.
- Metas definidas **antes** da rodada (ex.: fechamento ≤ 15 mm, tempo 25% menor, sem aumento de divergência).
- Testes: nativos para pose, gerador e lei de controle (cenários sintéticos com ruído); Python para o formato de missão/caminho.

**Riscos e mitigação:** precisão da pose depende de escala/bitola (por isso 6 antes); escorregamento em curva; tempo de sintonia. Mitigação: manter o modo discreto, desenvolver em PRs pequenas (pose → trajetória → controle → FSM → validação), cada uma com teste nativo.

---

## Sequência de trabalho sugerida

```text
Sprint 1: item 9 (dump na tarefa de rede, fila de comandos, limites, métricas)
Sprint 2: item 5 (missão default + parser + FSM + dashboard + testes)
Sprint 3: item 6a (NVS/acessores + calib hash nos logs)  →  6b (calibrar.py + rotinas)
Sprint 4: item 7 (instrumentação → A/B limpo → modelo/histerese)
Sprint 5+: item 8 (pose → trajetória → controle → FSM → A/B solo)
```

Cada sprint termina com: testes nativos e Python verdes, compilação no core 3.1.2, atualização de `DIARIO_ENGENHARIA.md`/`INICIO_V5.md`/`TODO.md`/`PLANO...md`, e - quando houver mudança de comportamento - uma rodada curta no solo antes de seguir.

**Sprint 1 (item 9) encerrado em 30/12/2026:** firmware gravado pela COM4 (upload OK, boot verificado: IMU, Wi-Fi em `192.168.0.103`, HTTP/WS ativos), testes de bancada via WebSocket executados sem cabo (limite de clientes, rajada START+STOP, dump completo, recusas durante o dump, retomada) e quadrado completo validado. Registro detalhado em `DIARIO_ENGENHARIA.md` e `INICIO_V5.md`. Próximo passo: item 5 (missões parametrizáveis).
