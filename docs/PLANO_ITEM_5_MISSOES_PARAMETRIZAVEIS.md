# Planejamento detalhado — Item 5: Missões parametrizáveis

> Documento de consulta gerado em 31/12/2026 a partir de
> `docs/PLANO_MEDIO_PRAZO_ITENS_5_A_9.md` e da leitura do firmware atual
> (`firmware_robo2wd_v5/`, `robo_monitor/`, testes e dashboard embarcado).
> É um plano de trabalho: não altera firmware nem parâmetros.

## 1. Decisões de contrato que precisam ficar fechadas primeiro

### 1.1 Missão = lista ordenada de segmentos, não de “lados”
- Uma missão é composta por **1 a 16 segmentos atômicos** do tipo `RETA` ou `PIVO`.
- O **quadrado padrão passa a ser representado por 8 segmentos**: `R500 +1`,
  `P90 +1`, `R500 +1`, `P90 +1`, `R500 +1`, `P90 +1`, `R500 +1`, `P90 +1`.
- O último pivô do quadrado padrão carrega uma **flag interna `FECHAR_360`**, que
  mantém exatamente o comportamento atual de `anguloAlvoFechamento()` — o 4º
  pivô continua mirando `360° − yawReal`.
- **Missões arbitrárias nunca fecham 360 automaticamente.** A flag não é exposta
  no texto inicialmente; só `missao_default` gera o quadrado com ela. Isso evita
  que uma missão terminada em pivô seja interpretada como “faltam 360°”.

**Consequência importante:** a telemetria passa a publicar `sd = 1..N` e `of = N`
(default `of = 8`, não mais 4). No gravador, a coluna `lado` passa a significar
**índice sequencial do segmento (1..N)**; `REC_SEG_MAX` sobe de 8 para 16. O CSV
continua compatível para leitura genérica, mas os significados e testes precisam
ser atualizados.

### 1.2 Três estados de missão
- **Rascunho:** alterado por `missao_limpar`, `missao_add`, `missao_default`.
- **Ativa:** última missão validada; sobrevive a `reset` e a paradas; é executada
  por `start`/`reset`.
- **Em execução:** cópia da ativa usada pela FSM. Comandos de diagnóstico (`reta`,
  `pivo`, `pivo360`, etc.) usam uma missão temporária de 1 segmento **sem alterar
  a ativa nem o rascunho**.

Ciclo de vida:
- Boot: ativa e rascunho = quadrado padrão.
- `missao_run`: valida o rascunho; se ok, copia para ativa e execução, reancora e
  **inicia**. Rejeitado durante execução, com dump pendente ou em
  `EMERGENCIA`/`FALHA`.
- `start`: executa a missão ativa a partir do segmento 1.
- `reset`: mantém a missão ativa e reinicia do segmento 1.
- `missao_get`: devolve **ativa e rascunho** (para conferência e para o dashboard
  mostrar o que está em execução vs. o que será executado). Isso é uma pequena
  extensão em relação ao plano inicial, necessária para não confundir staging
  com execução.

### 1.3 Comandos e respostas
Comandos novos no parser de texto compartilhado WS/ESP-NOW:

```text
missao_default
missao_limpar
missao_add r 500 1
missao_add p 90 -1
missao_run
missao_get
```

- `missao_add`: tipo `r`/`p`, valor positivo em mm/graus, sentido opcional
  `+1`/`-1` (default `+1`). O campo `rpm` e `flags` ficam reservados e
  **rejeitados** enquanto não houver implementação real.
- Faixas: reta `50–2000 mm`; pivô `1–360°`; sentido apenas `±1`; `1–16`
  segmentos.
- O dashboard aceita notação assinada (`R -500`, `P -90`) e converte para
  `valor absoluto + sentido` antes de enviar.
- `missao_add`/`missao_limpar` que falham devolvem um `ACK` de erro sem alterar o
  rascunho.

**Capacidade da fila e respostas:**
- Enviar 16 segmentos gera `limpar + 16 add + run` (18 comandos), acima da
  profundidade atual 8. Proponho aumentar `CMD_FILA_MAX` para **24** (verificar
  DRAM na compilação), manter o envio do dashboard espaçado em ~20–30 ms e usar
  ACK/erro para o cliente.
- `missao_get` devolve JSON paginado
  (`{"m":"missao","alvo":"ativa","pag":0,"pags":...,"seg":[...]}`), cada página
  ≤ 160 B, para caber tanto no WS quanto no payload de 250 B do ESP-NOW. As
  linhas usam o mesmo caminho de saída enfileirada do dump, drenado pela tarefa
  de rede, sem bloquear o loop.
- `gateway_espnow.py` precisa reconhecer `missao_*` na whitelist e tratar as
  linhas de resposta; o `gateway_espnow.ino` não precisa ser regravado só por
  isso.

---

## 2. Fases de implementação

### Sessão 1 — Modelo e parser puros (`firmware_robo2wd_v5/missao.h`)
- Criar header C++ puro, sem dependência de Arduino, para ser testável
  nativamente.
- Estruturas:

```cpp
struct MissaoSeg {
    uint8_t tipo;    // 0 = reta, 1 = pivô
    float   valor;   // mm ou graus
    int8_t  sentido; // +1 / -1
    uint8_t flags;   // interno: FECHAR_360
    float   rpm;     // reservado (fase 2)
};
struct Missao {
    uint8_t    n;
    uint8_t    flags;
    MissaoSeg  seg[MAX_MISSAO_SEG];
};
```

- Funções: `missaoDefault()`, `missaoLimpar()`, `missaoAdicionar()`,
  `missaoValidar()`, `missaoSerializar()`/`missaoDesserializar()` (para dump/NVS
  futura), `segundoAtual()`, `proximoSegmento()`, `missaoConcluida()`,
  `missaoIgual()`.
- `MAX_MISSAO_SEG = 16`; default com 8 segmentos e `FECHAR_360` no último pivô.
- Testes nativos em `tests/native/test_missao.cpp`: default, limites, `n = 1` e
  `n = 16`, segmentos consecutivos da mesma natureza, entradas inválidas, troca
  de sentido, round-trip de serialização.
- Definição de `missao_default` e do parser de `missao_add` no mesmo header ou
  em header próprio, sem tocar na FSM ainda.

### Sessão 2 — Firmware: comandos, missão em execução e FSM genérica
Arquivos principais: `fila_comandos.h`, `firmware_robo2wd_v5.ino`, `config.h`.

1. **Parser de comandos**
   - Adicionar `missao_default`, `missao_limpar`, `missao_add`, `missao_run`,
     `missao_get` em `codigoComandoTexto`.
   - Verificar tamanho dos tokens (`missao_limpar` tem 13 caracteres; `tok[16]`
     atual comporta) e do parâmetro (`r 2000 -1` cabe em 24 B).
   - Aumentar `CMD_FILA_MAX` para 24 e medir impacto na DRAM.

2. **Estado da missão**
   - `g_missaoAtiva`, `g_missaoRascunho`, `g_missaoExecucao`.
   - `reancorarTrajetoria()` deixa de resetar modos de quadrado e passa a preparar
     a execução da missão selecionada, com `g_segAtual = 1` e tipo do primeiro
     segmento.
   - `missao_run` valida, copia e inicia; `missao_limpar/add/default` só alteram
     rascunho; `missao_get` enfileira as páginas JSON de resposta.

3. **FSM generalizada**
   - Trocar `QUADRADO_LADOS`/`g_ladoAtual` por `g_missaoExecucao.n`/`g_segAtual`
     no runner.
   - Em `SUB_INICIAR_SEGMENTO`: consultar o tipo do segmento atual e chamar
     `iniciarMovimentoReta(valor, sentido)` ou
     `iniciarMovimentoCurva(valor, sentido)`.
   - Ao terminar o segmento: finalizar registro; se `g_segAtual >= n` →
     `CONCLUIDO` (inclusive se o último segmento for reta); senão incrementar e
     iniciar o próximo.
   - Remover a suposição de alternância reta/pivô. Sequências como
     `R500, R500`, `P90, P90`, terminar em reta e começar em pivô passam a
     funcionar.
   - O fechamento 360 só é aplicado quando o segmento tem `FECHAR_360` **e**
     `FECHAR_RUMO_ULTIMO_PIVO` está ativo em `config.h`.
   - Manter `STOP` prioritário, `reset`, bloqueio durante dump, `EMERGENCIA`,
     stall e proteções existentes.
   - Migrar `reta`, `retare`, `pivo`, `pivo360`, `pivo360r` para missões
     temporárias de 1 segmento, sem tocar na missão ativa; validar contra o
     comportamento atual.

4. **Telemetria e registros**
   - `sd`/`of` da telemetria WS/ESP-NOW/Serial e `pkt.totalLados` passam a usar
     `g_segAtual`/`g_missaoExecucao.n`.
   - `recorder.iniciarSegmento()` recebe o índice sequencial do segmento;
     `REC_SEG_MAX = 16`.
   - Revisar textos Serial que dizem “LADO x DE 4” para “SEGMENTO x DE N”.
   - Conferir que o JSON de telemetria continua abaixo de 249 B no ESP-NOW e de
     512 B no WS; `of=16` acrescenta apenas um dígito.

### Sessão 3 — Gravador, ferramentas Python e dashboard
1. **Gravador/replay**
   - `test_recorder.cpp`: 16 resumos, overflow, índice sequencial e formato `SEG`
     inalterado.
   - `robo_ws_logger.py`: atualizar docstring/coluna `lado` como índice do
     segmento; testar replay e `_segmentos.csv` com `N = 3`, `8` e `16`.
   - `gateway_espnow.py`: whitelist dos comandos de missão, tratamento de
     respostas `ACK`/JSON de missão e testes Python com fixtures.

2. **Dashboard embarcado (`wifi_telemetry.h`)**
   - Nova área de missão: `textarea` com uma linha por segmento
     (`R 500`, `P 90`, `P -90`, `R -500`), botões:
     - **Enviar** (`missao_limpar` + `missao_add`...; espaçado);
     - **Executar** (`missao_run`);
     - **Ler** (`missao_get`, mostrando ativa/rascunho);
     - **Restaurar padrão** (`missao_default`), indispensável para recuperar a
       flag `FECHAR_360` depois de uma missão customizada.
   - Extrair `parseMissaoTexto()` como função JS pura, testável com Node: linhas
     vazias/comentários, valores assinados, validação de faixas/limite de 16,
     rejeição de texto inválido.
   - `rotularSegmento(st, sd, of)` passa a usar `of` variável e
     “Segmento X de N”; atualizar `test_dashboard.py` com `N = 3/8/16`.
   - **Mapa:** o caminho ideal azul é hoje um quadrado fixo de 500 mm. Para
     missões arbitrárias ele ficaria errado. Proponho gerar o caminho ideal em
     JS a partir da missão ativa (reta/pivô + rumo), mantendo o quadrado idêntico
     ao atual para a missão padrão, e testar a geração sem Node/Canvas.
   - Ajustar o reset do rastro para reconhecer o início da execução em missões
     que começam por pivô, não apenas `RETA` com `sd === 1`.

3. **Compatibilidade**
   - Atualizar testes Python estáticos que procuram
     `rotularSegmento(d.st, d.sd, d.of)` e referências a `QUADRADO_LADOS`/4
     fixo.
   - Os logs antigos (`of=4`, `lado` repetido 1–4) continuam legíveis pelo
     logger/replay; documentar a mudança de semântica.

### Sessão 4 — Compilação e validação no solo (regressão obrigatória)
1. Rodar todas as suítes nativas e Python; compilar no core
   `esp32:esp32@3.1.2`, registrar flash/RAM e confirmar folga.
2. Gravar via COM4; avisar o usuário e **aguardar confirmação de que o USB foi
   solto** antes de qualquer movimento.
3. **Regressão do quadrado padrão:** 3 execuções de `start` sem missão enviada:
   - 8 segmentos concluídos, status 0;
   - `sd = 1..8`, `of = 8`;
   - 8 linhas `SEG` no dump;
   - `yawReal` final, derivas das retas e giros dos pivôs 1–3 dentro da
     variabilidade dos testes recentes;
   - 4º pivô fechando em 360° pela flag `FECHAR_360`.
4. **Missão customizada via WebSocket:** `R 500, P 90, R 500`:
   - 3 segmentos no `SEG`, `CONCLUIDO`, último segmento reta;
   - `missao_get` confere com o enviado;
   - `reset` repete a mesma missão do segmento 1;
   - `start` posterior continua repetindo a missão ativa;
   - `missao_default` + `run` restaura o quadrado.
5. **Rejeições e segurança:**
   - missão vazia, valor fora de faixa, sentido inválido, 17 segmentos e texto
     malformado → rejeitados sem mover;
   - `missao_run` durante movimento rejeitado;
   - `stop` durante missão encerra com status 1 no segmento interrompido;
   - `missao_get` não bloqueia o loop.

### Sessão 5 — ESP-NOW, casos extremos e fechamento
- Validar carga/execução de missão pelo gateway na COM5, com comandos
  `missao_*` e respostas paginadas; conferir 3 segmentos e dump/replay.
- Testar rajada de 16 `missao_add` (fila de 24) e dump com 16 `SEG`; se possível,
  executar missão longa em bancada/piso com o usuário presente.
- Cobrir `N = 16` em testes nativos/Python e com dados reais ou sintéticos.
- Atualizar `docs/DIARIO_ENGENHARIA.md`, `INICIO_V5.md`, `TODO.md`,
  `PLANO_MELHORIAS_TESTES_MOVIMENTO_V5.md`,
  `PLANO_MEDIO_PRAZO_ITENS_5_A_9.md` (status do item 5) e `MANUAL_TECNICO.md`
  (sintaxe das missões, `sd/of`, `lado` como segmento, comandos e respostas).
- Só então considerar a etapa 5 encerrada.

---

## 3. Riscos e mitigações

| Risco | Mitigação |
|---|---|
| Regressão no quadrado validado | Default = cópia exata do comportamento, inclusive flag de fechamento; 3 execuções de regressão antes de validar missões customizadas |
| Fechamento 360 aplicado por engano em missão arbitrária | Flag interna só no default; FSM aplica apenas se flag + macro `FECHAR_RUMO_ULTIMO_PIVO` |
| Fila de comandos descartar segmentos no envio em lote | `CMD_FILA_MAX` 24, envio espaçado no dashboard, ACK de erro e teste de rajada com 16 segmentos |
| Resposta de `missao_get` estourar 160 B/250 B | JSON paginado com 2–4 segmentos por linha; teste de reassembly no dashboard e gateway |
| Mudança de `of=4` para `of=8` e de `lado` quebrar logger/dashboard | Atualizar consumidores e tests com N variável; logs antigos continuam genéricos |
| Mapa ideal fixo induzir a erro em missões arbitrárias | Gerar caminho ideal a partir da missão ou ocultar o quadrado fixo fora do padrão |
| Diagnósticos `reta/pivo` sobrescreverem a missão ativa | Usar cópia de execução temporária de 1 segmento |
| Falta de memória DRAM após aumentar fila e `REC_SEG_MAX` | Medir na compilação; se necessário, manter fila em 16–20 ou usar comando de carga em lote apenas se a DRAM ficar apertada |

## 4. Fora do escopo inicial (fase 2)
- `rpm`/`flags` configuráveis por segmento.
- Persistência da missão em NVS (deixar para o item 6, que estrutura a NVS de
  calibração; boot continua no quadrado padrão).
- Missão hash/metadados nos logs (item 6).
- Novos tipos de segmento (arco/caminho contínuo — item 8).
- Editor visual avançado no dashboard.

## 5. Critério de saída
- Suítes nativas e Python verdes, incluindo novos testes de missão, fila,
  recorder, dashboard e replay com `N = 3`, `8` e `16`.
- Firmware compilando no core 3.1.2 com folga de RAM/flash documentada.
- Quadrado padrão sem regressão mensurável em 3 execuções no solo.
- Missão de 3 segmentos via WebSocket e via ESP-NOW concluindo corretamente,
  com `missao_get` conferindo e dump/replay registrando os segmentos certos.
- Rejeições, `reset`, `stop` e restauração do padrão validados; documentação
  atualizada.
