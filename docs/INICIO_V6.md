# Início da Versão 6 — missões parametrizáveis

## Estado de partida

A V6 começa como cópia fiel da V5 homologada. A V5 foi preservada em
`legacy/firmware_robo2wd_v5/` e não deve receber novas alterações; o
desenvolvimento ativo ocorre em `firmware_robo2wd_v6/`, com o sketch
`firmware_robo2wd_v6.ino`.

Critérios de referência herdados da V5:

- Core obrigatório `esp32:esp32@3.1.2` (o core 3.3.12 estoura `.dram0.bss`).
- Comportamento padrão idêntico ao quadrado validado na V5: retas de 500 mm,
  pivôs de 90° anti-horário e fechamento em 360° no último pivô.
- Frenagem ativa, fusão sensorial, correção de rumo em retas e telemetria
  adaptativa mantidos sem alteração de ganhos.

O plano de implementação está em
`docs/PLANO_ITEM_5_MISSOES_PARAMETRIZAVEIS.md`.

## Implementação da V6 (item 5 — 31/12/2026)

### Modelo e contrato de missão (`missao.h`)

- Missão = 1 a 16 segmentos atômicos, executados em ordem.
- Segmento de reta: `R <mm> [sentido]`, com 50–2000 mm; segmento de pivô:
  `P <graus> [sentido]`, com 1–360°. Valor sempre positivo; o sinal/`sentido`
  (`+1` ou `-1`, default `+1`) define frente/ré ou anti-horário/horário.
- Missão padrão (`missaoDefault`): 8 segmentos
  `R 500, P 90, R 500, P 90, R 500, P 90, R 500, P 90`, com flag interna
  `FECHAR_360` apenas no último pivô. Missões arbitrárias nunca fecham 360°
  automaticamente.
- Validação rejeita missão vazia, tipo inválido, valor fora da faixa, sentido
  fora de ±1, flag de fechamento em segmento que não seja o último pivô e mais
  de 16 segmentos. Parser, validação e serialização são C++ puro, testados em
  `tests/native/test_missao.cpp`.

### Comandos e FSM

- Novos comandos (WebSocket, ESP-NOW e gateway):
  `missao_default`, `missao_limpar`, `missao_add <r|p> <valor> [sentido]`,
  `missao_run` e `missao_get`.
- `missao_default`/`missao_limpar`/`missao_add` editam o rascunho.
  `missao_run` valida o rascunho, promove-o a missão ativa e inicia a execução.
- Respostas de comando saem pelo canal de origem como
  `ACK:<comando>:ok` ou `ACK:<comando>:erro:<motivo>`.
- `missao_get` envia JSON paginado (`{"m":"missao","alvo":"ativa|rascunho","pag":...,"pags":...,"n":...,"seg":[...]}`)
  com até 3 segmentos por página, pela mesma fila de dump (cabe no limite do
  ESP-NOW e no buffer do WebSocket).
- `start` e `reset` executam a missão ativa (no boot, o quadrado padrão). Os
  diagnósticos `reta`/`retare`/`pivo`/`pivo360`/`pivo360r` usam uma execução
  temporária de 1 segmento, sem alterar a missão ativa nem o rascunho.
- A FSM foi generalizada para executar qualquer sequência, inclusive missões
  que começam por pivô ou têm segmentos consecutivos do mesmo tipo.
- `sd` na telemetria e `lado` no CSV passam a ser o índice sequencial do
  segmento (`1..N`), com `of = N` (`N = 8` na missão padrão). `REC_SEG_MAX`
  passou de 8 para 16.

### Dashboard e ferramentas

- Reestruturação do monitor (01/01/2027, ver `docs/PLANO_MONITOR.md`):
  - **Dois mapas lado a lado** (empilhados no celular), com o inativo apagado.
    Apenas o mapa em uso desenha rastro real e robô; ambos mostram seu caminho
    esperado. O rastro real usa o rumo real, relativo ao yaw capturado no
    início de cada execução.
  - **Mapa predefinido:** seletor com Quadrado 500 (`missao_default`, mantém
    `FECHAR_360`), Retângulo 500×300, Triângulo equilátero 500, Losango e Ida
    e volta 500. Mantém a janela −100…600 mm do quadrado V5 e a pose inicial
    (500, 0) rumo +Y; o desenho esperado muda conforme o preset selecionado.
  - **Mapa de waypoints:** área −500…+500 mm, robô no centro (0,0) rumo +Y.
    Clique adiciona waypoint, compilado em pivô pelo menor arco + reta (até
    16 segmentos, retas ≥ 50 mm). Inclui pivô final opcional (volta ao rumo
    +Y), fechar no início e limpar.
  - **Editor de missão:** caixa de texto `R/P` sincronizada com os waypoints
    (comentários `#`/`//`, máx. 16 segmentos), botões Aplicar, Ler do robô e
    importar arquivo `.txt` via navegador.
  - **Barra superior:** START predefinido, START missão do usuário, um único
    STOP, diagnósticos mantidos, Download CSV e Dump. O envio usa
    `missao_limpar`/`missao_add`/`missao_run` (ou `missao_default` +
    `missao_run` no quadrado) aguardando cada `ACK`. Diagnósticos limpam o
    rastro e usam o último mapa ativo, sem desenhar o ideal da missão.
  - Dados de diagnóstico e posição (X/Y/θ) foram para um card próprio abaixo
    dos mapas, acima dos gráficos.
- `robo_monitor/gateway_espnow.py` aceita os comandos `missao_*` e imprime
  `ACK:` e páginas JSON de missão sem confundi-las com telemetria CSV.

### Memória (DRAM) e ajustes de capacidade

- `MissaoSeg` foi ordenada para ocupar 8 bytes no ESP32 (float + 3 bytes de
  metadados).
- A execução normal usa a própria missão ativa; o diagnóstico usa apenas um
  segmento temporário, evitando uma terceira cópia da missão.
- `CMD_FILA_MAX = 18` (comporta `missao_limpar` + 16 `missao_add` +
  `missao_run` em rajada) e `CMD_PARAM_MAX = 20`.
- Para manter `.dram0.bss` dentro do limite do core 3.1.2,
  `REC_MAX_SAMPLES` foi ajustado de 1660 para 1640 (20 × 44 B = 880 B; ~82 s a
  20 Hz). A fila de telemetria permanece com 8 pacotes.
- `_respTexto` guarda apenas ACKs curtos (40 B); as páginas de `missao_get`
  vão direto para a fila de dump.

## Compilação e testes

- Compilação no core obrigatório `esp32:esp32@3.1.2` (após o novo dashboard,
  01/01/2027): **1.195.208 B de flash (91%)** e **124.496 B de RAM global
  (37%)** — a UI maior consome apenas flash (PROGMEM), RAM inalterada.
- **6 suítes nativas** verdes: `test_cinematica.cpp`, `test_pivo.cpp`,
  `test_recorder.cpp`, `test_fusao.cpp`, `test_fila_comandos.cpp` e
  `test_missao.cpp`.
- **48 testes Python** verdes, sem skips, incluindo compilação de waypoints e
  validação dos presets em Node. Os testes de dashboard usam o Node embarcado
  do Hermes quando o `node` do PATH é apenas um shim sem versão ativa.

## Implantação e validação (01/01/2027)

- Firmware V6 com o dashboard reestruturado gravado na COM4 (core
  `esp32:esp32@3.1.2`) e boot verificado: `ROBO 2WD - ESP32 V6`, IMU BMI160
  com bias +0,013 °/s, Wi-Fi conectado (`192.168.0.103`), HTTP/WS ativos, ESC
  armado e missão padrão de 8 segmentos carregada.
- Dashboard novo confirmado no ar via HTTP (dois mapas, seletor de presets,
  START predefinido/missão, importação `.txt` e pivô final).
- O operador executou vários testes de campo no robô e relatou que tudo
  funcionou como esperado. Os testes não geraram registro numérico detalhado
  nesta etapa; novos testes conjuntos serão feitos no futuro.

## Pendências e próximos passos

1. Continuar os testes de campo em conjunto (presets, missões por waypoints,
   arquivos `.txt` e diagnósticos), registrando métricas e logs no
   `DIARIO_ENGENHARIA.md` quando disponíveis.
2. Manter a regra de segurança: **desconectar o USB e confirmar com o
   operador antes de qualquer teste de movimento.**
