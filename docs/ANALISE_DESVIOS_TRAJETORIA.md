# Análise dos desvios de trajetória — 30/12/2026

Análise dos quadrados completos de 30/12/2026 (WebSocket e ESP-NOW) e
comentários sobre o que ainda causa desvio e o que pode tornar o movimento
mais preciso. Nenhuma alteração de firmware foi feita a partir desta análise;
as sugestões abaixo são hipóteses e propostas de próximo passo.

## Situação atual do projeto (30/12/2026)

- **Firmware ativo:** `firmware_robo2wd_v5/` (ESP32 Arduino Core 3.1.2),
  compilado em 1.164.660 B de flash (88%) e 124.552 B de RAM (38%), gravado
  pela COM4. Gateway ESP-NOW compilado em 896.024 B e gravado pela COM5.
- **Item 9 do plano de médio prazo concluído:** fila FIFO única
  (`fila_comandos.h`) para WebSocket e ESP-NOW, STOP prioritário, dump remoto
  enfileirado pelo `loop()`, limite `MAX_WS_CLIENTS = 3` e contadores de
  diagnóstico no Serial.
- **ESP-NOW validado em bancada:** telemetria JSON sem truncamento (formato
  completo com fallback ≤ 249 B), `WIFI_PS_NONE` no robô, gateway com unicast
  + ACK/retentativas e busca automática de canais 1–13; `gateway_espnow.py`
  salva o dump em `<csv>_dump.txt` e reconhece `REC`/`SEG`/marcadores.
- **Quadrados completos de 30/12/2026:**
  - WebSocket (`robo_monitor/logs/quadrado_20261230_181204/`): `CONCLUIDO`
    em 21,65 s; retas 499,2–500,5 mm; pivôs 89,4°–91,1°; `yawReal = 350,8°`
    (erro −9,2°); divergência final −22,6°; dump 413 `REC` + 8 `SEG`.
  - ESP-NOW (`robo_monitor/logs/quadrado_espnow_20261230_185354/`):
    `CONCLUIDO` em 20,98 s; retas 499,3–500,6 mm; pivôs 90,2°–90,8°;
    `yawReal = 353,18°` (erro −6,82°); divergência final −14,70°; dump 388
    `REC` + 8 `SEG` em 42,07 s com replay OK; telemetria JSON 303/303 válida
    (~14,4 Hz efetivos em movimento — broadcast sem ACK).
- **Testes:** 5 suítes nativas e 38 testes Python verdes (1 skip).
- **Pendências:** queda/reconexão do AP em campo; limitação conhecida de, se
  o Wi-Fi falhar no boot, os servidores HTTP/WS não subirem depois
  (`_servidoresAtivos` permanece falso), embora o ESP-NOW possa operar.
- **Próximo passo do plano:** item 5 (missões parametrizáveis).

## Dados observados

### Resumo comparativo

| Métrica | WebSocket | ESP-NOW |
|---|---|---|
| Duração (`RETA` → `CONCLUIDO`) | 21,65 s | 20,98 s |
| Retas (mm, alvo 500) | 499,2–500,5 | 499,3–500,6 |
| Pivôs (graus, alvo 90) | 89,4–91,1 | 90,2–90,8 |
| `yawReal` final | 350,8° (erro −9,2°) | 353,18° (erro −6,82°) |
| `yawOdom` final | 356,9° | 349,51° |
| `yawAbs` final | 334,3° | 334,81° |
| Divergência final (`yawAbs − yawOdom`) | −22,6° | −14,70° |
| Fechamento estimado | ~54,5 mm (soma vetorial) / 50,4 mm (integração `REC` das retas) | 53,7 mm (soma vetorial) / 77,3 mm (integração `REC` das retas) |
| Bateria | ~7,9–8,1 V | 7,47–7,64 V (final 7,60 V) |
| Dump | 413 `REC` + 8 `SEG` | 388 `REC` + 8 `SEG` |

### Deriva de rumo por segmento (ESP-NOW)

| Segmento | `yawEst` | Inércia | Δ IMU (`yawAbs`) | Δ odometria (`yawOdom`) |
|---|---|---|---|---|
| Reta 1 | −1,30° | −0,90° | −0,40° | −1,10° |
| Pivô 1 | 89,20° | +5,20° | +85,30° | +91,10° |
| Reta 2 | 89,00° | −1,30° | +1,20° | −1,30° |
| Pivô 2 | 179,20° | +5,60° | +84,60° | +86,10° |
| Reta 3 | 172,70° | −0,70° | **−5,80°** | +0,60° |
| Pivô 3 | 263,30° | +5,20° | +85,30° | +87,20° |
| Reta 4 | 262,40° | −0,80° | 0,00° | −1,00° |
| Pivô 4 | 353,20° | +6,20° | +84,60° | +87,80° |

Deriva de rumo nas retas (`yawEst`): −1,3° / −0,2° / **−6,5°** / −0,9°.

### Assimetria de rodas

- Fim das retas (ESP-NOW): `ticksM1 − ticksM2` = −72 / −96 / −36 / −74;
  RPM médio M1 − M2 = −0,24 / −0,29 / −0,23 / −0,19.
- Fim das retas (WebSocket): −73 / −118 / −179 / −119; RPM médio M1 − M2
  entre −0,32 e −0,65.
- A roda esquerda (M1) termina sistematicamente atrás da direita em todos os
  lados e nos dois enlaces.

## Insights

1. **O erro de rumo acumula quase todo nas retas, não nos pivôs.** Os pivôs
   ficam dentro de ≤ 0,8° do alvo; o `yawReal` final erra −7° a −9°. Cada reta
   perde ~1–1,5° de rumo e a reta 3 do ESP-NOW sofreu um evento de −5,8° no
   IMU contra +0,6° na odometria — assinatura de derrapagem/perturbação
   física (pneu, emenda, cabo, bateria a 7,6 V contra ~8,0 V no WS), não de
   ruído do giroscópio (`gyroBias` 0,00–0,01 °/s ≈ 0,2° em 20 s).
2. **A correção de rumo na reta é fraca para perturbações.** Em
   `firmware_robo2wd_v5.ino` (linhas 588–602):
   `sync_corr = (ticksM1 − ticksM2) × K_SYNC(0,15) + yawError × IMU_KP_YAW_RETA(2,0)`,
   com clamp de ±50 µs. Um erro de 3° gera apenas 6 µs num PWM de ~1650 µs;
   o clamp só atua a partir de 25°. É um controle proporcional suave, sem ação
   integral de rumo: contém a deriva lenta, mas não rejeita um escorregão de
   5–6°. O termo de sincronismo usa a diferença acumulada de ticks desde o
   início do segmento (comporta-se como integral) e só compensa parcialmente
   a assimetria mecânica/elétrica entre as rodas.
3. **A fusão sensorial está desligada (`FUSAO_SENSORIAL_ATIVA 0`).** A
   divergência `yawAbs − yawOdom` cresce a cada pivô (ESP-NOW: +0,7° → −5,1°
   → −4,2° → −12,4° → −14,7°; WS: −1,3° → −22,6°). O motivo é estrutural:
   `yawAbs` (IMU) congela no corte (~85°), enquanto a inércia de 5–6° só
   entra em `yawReal` via `g_inerciaTotal`; a odometria já lê ~90°. O filtro
   complementar existe e roda em paralelo (`yawFundido`), mas não é usado no
   controle nem na telemetria principal. Há duas estimativas independentes
   divergindo até 15–23° e nenhuma delas realimenta o controle de rumo.
4. **A inércia dos pivôs é grande e variável.** `inercia` por pivô:
   4,6–6,2° (variação de 1,6°). A antecipação de 5,7°
   (`PIVO_ANTECIPACAO_GRAUS`) compensa a média, mas a variabilidade entre
   pivôs é hoje a maior fonte de erro angular individual. Como os 4 pivôs são
   sempre no mesmo sentido, os resíduos somam.
5. **O lado 3 é o pior segmento nos dois testes.** Isso sugere que não é
   azar de uma corrida: há algo no terceiro lado (posição no piso, curva do
   cabo de alimentação ou a região em que o robô já está mais longe do ponto
   de partida) que favorece a deriva.
6. **Observação sobre aquisição:** a telemetria ESP-NOW em broadcast chega a
   ~14,4 Hz efetivos em movimento (alvo 20 Hz; 16 intervalos > 150 ms, máximo
   505 ms). Comandos e dump usam unicast/ACK e não foram afetados. Enviar a
   telemetria em unicast para o MAC do gateway melhoraria a observabilidade,
   mas não a precisão em si.

## O que poderia tornar o movimento mais preciso (ordem de custo/benefício)

1. **Fechar o rumo no último pivô (maior ganho imediato, baixo risco).**
   Em vez de o 4º pivô mirar sempre +90°, mirar `360° − yawReal_atual`, usando
   a estimativa global. Zera o erro acumulado de −7°/−9° sem tocar no controle
   das retas e sem alterar o comportamento validado dos 3 primeiros lados.
2. **Reforçar o controle de rumo na reta.** Aumentar `IMU_KP_YAW_RETA`
   (ex.: 2,0 → 4–6) e/ou adicionar um termo integral curto no erro de rumo;
   testar em retas isoladas de 1 m antes do quadrado. Atenção ao clamp de
   ±50 µs e ao sinal (o comentário na linha 593 registra que inverter o sinal
   piorou muito).
3. **Fundir as estimativas de verdade.** Ligar `FUSAO_SENSORIAL_ATIVA` em
   modo de teste (ou pelo menos realimentar `yawFundido` no controle) e
   comparar `yawFundido` vs `yawAbs`/`yawOdom` nos dumps. O peso de 0,03 em
   reta serve para conter o drift lento do IMU; incluir a inércia na estimativa
   global resolve a divergência crescente por pivô.
4. **Reduzir a inércia do pivô.** Baixar um pouco `VELOCIDADE_GIRO_RPM`
   (20 → 17–18 RPM) ou antecipar a frenagem, recalibrando
   `PIVO_ANTECIPACAO_GRAUS` com medição real no chão. Ganho esperado: pivôs
   mais repetíveis (hoje ±0,8°).
5. **Calibrar o trim das rodas.** A esquerda termina sistematicamente atrás;
   medir o fator de ticks por roda em reta longa e aplicar um trim fixo (ou
   PI de sincronismo por ciclo, não acumulado) para reduzir a assimetria de
   −36 a −179 ticks.
6. **Revisar piso/cabos do lado 3** e repetir o quadrado com a bateria na
   mesma faixa (~8,0 V); a corrida ESP-NOW foi a 7,6 V, o que muda
   torque/aderência.
7. **Opcional, para diagnóstico:** telemetria ESP-NOW em unicast para o MAC
   do gateway elevaria a taxa de 14,4 Hz para perto de 20 Hz e daria dumps e
   telemetria mais densos para localizar exatamente onde cada deriva começa.

## Status da implementação (31/12/2026)

| Item | Status | Observação |
|---|---|---|
| 1. Fechar rumo no último pivô | Implementado e validado no solo | `FECHAR_RUMO_ULTIMO_PIVO 1`, `anguloAlvoFechamento()`; 4º pivô mirou 96,1° e fechou em 360,10° |
| 2. Reforçar controle de rumo na reta | Implementado e validado no solo | `IMU_KP_YAW_RETA 4.0`, `IMU_KI_YAW_RETA 0.5` com clamp de 20 µs e reset por segmento |
| 3. Ativar/realimentar fusão | Implementado e validado no solo | `FUSAO_SENSORIAL_ATIVA 1`; erro de rumo da reta usa `g_yawFundido` desde `g_yawStartGlobal` |
| 4. Reduzir inércia do pivô | Implementado e validado no solo | `VELOCIDADE_GIRO_RPM` 20 → 18 RPM; inércia média caiu para 5,1°; recalibração fina da antecipação opcional |
| 5. Trim das rodas | Implementado; calibração fina pendente | `TRIM_RODA_M1 1.010`, `TRIM_RODA_M2 1.000` via `aplicarTrimRpm()` na reta |
| 6. Piso/cabos lado 3 | Verificado em outro local; revisão visual preventiva | Quadrado em outro local (31/12 ~14:04): `yawReal = 360,50°`, derivas -1,5 / -2,0 / -1,3 / -0,8°; anomalia do lado 3 não se repetiu |
| 7. Telemetria ESP-NOW unicast | Implementado e validado no solo | `ESPNOW_GATEWAY_MAC` = gateway da COM5 (`3C:71:BF:9D:54:68`) confirmado; 20 Hz em movimento e quadrado completo via ESP-NOW (`yawReal = 360,26°`) |

Compilação após os itens (core 3.1.2): 1.165.504 B de flash (88%) e
124.560 B de RAM (38%); 5 suítes nativas e 40 testes Python verdes (1 skip).
Validação no solo em 31/12/2026 (WebSocket, `robo_monitor/logs/quadrado_ws_20261231_135031/`):
`CONCLUIDO` em 22,57 s, `yawReal = 360,10°` (erro +0,10° vs 360°), derivas
das retas -3,2 / -1,2 / -0,1 / -0,4°, pivôs 1–3 em 89,8 / 90,3 / 89,2° e 4º
pivô fechando em 360,1° com 96,1° de giro intencional; inércia média dos pivôs
5,1° (antes 5,5°); dump com 415 `REC` + 8 `SEG` (todos status 0). O item 7 foi
validado em seguida via ESP-NOW unicast com o gateway na COM5 (MAC
`3C:71:BF:9D:54:68` confirmado): quadrado em 21,65 s, `yawReal = 360,26°`,
intervalo mediano de telemetria 50 ms (20 Hz) em movimento e dump com 404 `REC`
+ 8 `SEG` (`robo_monitor/logs/quadrado_espnow_20261231_135707/`). Pendente
apenas a revisão física do piso/cabos do lado 3 (item 6). Detalhes por item em
`docs/DIARIO_ENGENHARIA.md`.

## Resumo

Os pivôs já estão bons (≤ 0,8°). O erro final de −7° a −9° vem de **deriva
acumulada nas retas**, agravada por uma correção de rumo proporcional fraca,
por uma assimetria consistente entre as rodas e por um evento de escorregamento
no lado 3. A fusão IMU+odometria já implementada está em modo sombra e não
está sendo usada. O ajuste mais barato e seguro é **corrigir o alvo do último
pivô para fechar 360°**; o mais estrutural é **reforçar o loop de rumo na reta
e ativar/realimentar a fusão**.

## Referências

- Logs WebSocket: `robo_monitor/logs/quadrado_20261230_181204/`
  (`dump.txt`, `resumo_raw.json`).
- Logs ESP-NOW: `robo_monitor/logs/quadrado_espnow_20261230_185354/`
  (`dump.txt`, `telemetry.jsonl`, `analise.json`, `replay.csv`).
- Firmware: `firmware_robo2wd_v5/firmware_robo2wd_v5.ino` (loop de controle,
  `sync_corr` e `yawReal`), `config.h` (`IMU_KP_YAW_RETA`,
  `PIVO_ANTECIPACAO_GRAUS`, `DIST_RODAS_MM`, `FUSAO_SENSORIAL_ATIVA`,
  `VELOCIDADE_GIRO_RPM`), `robo_matematica.h` (filtro complementar).
- Contexto: `docs/INICIO_V5.md`, `docs/MANUAL_TECNICO.md`,
  `docs/DIARIO_ENGENHARIA.md`, `docs/PLANO_MEDIO_PRAZO_ITENS_5_A_9.md`.
