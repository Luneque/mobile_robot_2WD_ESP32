# Plano de melhorias e validação dos movimentos — V5

## Objetivo

Organizar as próximas etapas de calibração e melhoria do robô com base nos
ensaios de quadrado feitos em 18/12/2026. O plano prioriza entender a diferença
entre IMU e odometria, obter medições completas por segmento, corrigir a
indicação de progresso do dashboard e validar mudanças com repetições
controladas.

Este documento é um plano de trabalho. Não altera parâmetros nem firmware.
Implementações futuras devem ser feitas somente em `firmware_robo2wd_v5/`;
`legacy/firmware_robo2wd_v4/` continua como referência arquivada.

## Atualização de ensaios — 22/12/2026

Antes desta execução, foi compilado e gravado na COM4 o firmware V5 com
feedforward PWM×RPM individual por motor (ver `pid_controller.h`). O robô foi
testado no solo, sem USB, pelo botão START do dashboard; os quatro lados e
pivôs terminaram em `CONCLUIDO`.

| Medida do CSV | Resultado |
|---|---:|
| Média de RPM M1 nas quatro retas | 26,6–27,4 RPM |
| Média de RPM M2 nas quatro retas | 26,9–27,7 RPM |
| Diferença média M1−M2 nas retas | −0,4 a −0,2 RPM |
| Diferença de PWM média M1−M2 nas retas | +38 a +53 µs |
| Módulo médio de RPM nos pivôs, M1/M2 | aproximadamente 7,3–8,2 / 7,5–8,1 RPM |
| Rumo real final / odometria final | +355,7° / +326,9° |
| Divergência final IMU−odometria | +28,7° |

CSV: `telemetria_1797984145443.csv` (Downloads local do operador; não está
versionado no repositório). RPM das retas ficou próximo entre motores, com
PWM diferente conforme esperado pelas curvas individuais. Os valores agregam
rampas e desacelerações, portanto não representam uma comparação apenas em
regime constante. A diferença angular IMU–odometria continua aberta; este
quadrado não determina se ela vem de bitola, escala de encoder, escorregamento
ou outros efeitos. Também não houve medição física independente de fechamento
neste ensaio.

**Próximo passo:** repetir retas isoladas e pivôs com medição física e
telemetria segmentada, mantendo a configuração; medir a rotação em ré dos dois
motores antes de assumir simetria da curva. Não alterar `DIST_RODAS_MM` ou
ganhos com base apenas no resultado deste quadrado.

## Status de implementação — 25/12/2026

Implementação das Etapas 3 e 4 em `firmware_robo2wd_v5/`, sem alterar parâmetros
de movimento (bitola, diâmetro, antecipações, frenagem, velocidades ou ganhos).
O firmware compila; **não houve ensaio no solo**, então isto não é validação
física.

- **Etapa 0 (baseline):** commit `8b3201f` (22/12) é a V5 com feedforward
  individual por motor. Compila com 1.162.564 B de flash (29% da partição
  custom) e 124.576 B de RAM global (38%).
- **Etapa 3 — resumo por segmento (implementado):**
  - `telemetry_recorder.h`: tabela `RecSegmento` (8 entradas, limpa no
    reancorar) com ticks no corte e estabilizados, timestamps de início/corte/
    estabilização, yaw de corte/final, inércia, bateria e status (0 concluído,
    1 interrompido). O dump Serial/WS imprime as linhas `SEG,...` depois das
    amostras `REC,...`.
  - `firmware_robo2wd_v5.ino`: registro no início/corte/fim de cada segmento;
    publicação no JSON WS (`rs,rti,rtc,rte,rl,rtype,rc1,rc2,re1,re2,ryc,rye,ri,
    rv,rst`) e limpeza no início do próximo segmento. Parada remota, bateria crítica e estol geram resumo com status 1.
  - `robo_monitor/robo_ws_logger.py`: grava `<sessao>_segmentos.csv` com uma
    linha por resumo (sem duplicar os pacotes de 2 Hz); `--replay` escreve
    `<saida>_segmentos.csv` quando o dump tem linhas `SEG`.
  - Testes novos em `tests/native/test_recorder.cpp` (campos, ordem, corte
    único, status, tipo) e 4 casos em `tests/python/test_ferramentas.py`
    (replay com/sem resumo, mapeamento do logger, deduplicação).
- **Etapa 4 — progresso no dashboard (implementado e testado):**
  - `rotularSegmento()` centraliza a exibição: `CONCLUIDO` → "Concluído",
    `EMERGENCIA`/`FALHA` → "Interrompido", senão "Lado N de 4". Isso evita o
    "5 de 4" interno e cobre parada/interrupção.
  - `tests/python/test_dashboard.py` extrai a função do header e a roda com
    Node (pula se não houver Node); cobre AGUARDO, lados 1–4 e estados finais.
- **Etapas 1, 2 e 5 (pendentes, físicas):** medições de pivô/reta com ré/trena
  e repetições controladas. Não alterar `DIST_RODAS_MM`, diâmetro, antecipações,
  frenagem nem ganhos com base no quadrado de 22/12. Use o protocolo abaixo e
  os CSVs brutos; só altere um parâmetro por rodada.

## Protocolo de medição (Etapas 1, 2 e 5)

Registre sempre: commit/versão do firmware, perfil, piso, carga, tensão antes/
depois (multímetro; o ADC é acompanhamento), posição inicial, ponto de referência
e o arquivo CSV bruto. Repetições inválidas vão para a tabela com o motivo.

| Ensaios | O que medir | Como | N mínimo |
|---|---|---|---|
| Pivô 360° (Etapa 1) | yawAbs no corte, yawReal após estabilizar, ticks das duas rodas, bateria, ângulo externo | 5 repetições por sentido, robô no solo, parado entre repetições; marco externo para 360° | 10 (5+cada) |
| Reta 500 mm ida/volta (Etapa 2) | distância real no centro do eixo, desvio lateral, ticks no corte/estabilizado, yaw no corte/final, bateria | 5 por sentido, partir do mesmo marco, medir no centro do eixo (não numa roda) | 10 (5+cada) |
| Pivô 90° isolado (Etapa 2) | ângulo externo após parada total, ticks, inércia | 5 por sentido; esperar o robô parar antes de medir | 10 (5+cada) |
| Quadrado A/B (Etapa 5) | erro por reta, ângulo por pivô, fechamento físico, `yawReal-yawOdom`, tempo, tensão | 5 por condição, ordem alternada, piso/carga/início iguais; invalidar colisão/levantamento/bateria fora da faixa | 10 no total |

Leitura dos dados: o CSV de amostras continua com 17 colunas (REC) e o novo
`*_segmentos.csv` tem 15 colunas (`ts_ms,lado,tipo,ts_inicio_ms,ts_corte_ms,
ts_est_ms,ticks_corte_esq,ticks_corte_dir,ticks_est_esq,ticks_est_dir,
yaw_corte_deg,yaw_est_deg,inercia_deg,vbat_v,status`). O replay do dump gera
os dois; o logger remoto gera o resumo em tempo real. Compare medianas e
dispersão, não só a média, e só declare melhora se o efeito superar a variação
das repetições.

## Evidências que motivam o plano

Foram comparados dois quadrados completos:

| Indicador | Ensaio 1 | Ensaio 2, bateria substituída |
|---|---:|---:|
| Tensão indicada pelo dashboard | 7,47 V | 8,42 V |
| Pose final estimada pelo mapa | X≈462 mm, Y≈−25 mm | X≈495 mm, Y≈1 mm |
| Distância estimada ao início | ≈39 mm | ≈5 mm |
| Yaw real final (`yawReal`) | 353,85° | 361,45° |
| Yaw de corte (`yawAbs`) | 339,27° | 342,72° |
| Yaw por odometria (`yawOdom`) | 315,75° | 322,94° |
| Diferença no corte (`diverg`) | 23,53° | 19,78° |

O mapa é uma estimativa interna, não uma medição externa da pose. A diferença
`yawReal - yawOdom` ficou em aproximadamente 38,1° e 38,5° nos dois ensaios;
portanto, a queda de `diverg` no segundo teste não significa que o desacordo
final IMU/odometria tenha sido resolvido. A odometria também ficou
aproximadamente 11% abaixo do yaw real acumulado nos dois percursos. Isso
justifica medir a bitola efetiva, sem assumir que toda a discrepância vem dela.

O valor de aproximadamente 107 mm, obtido ao escalar os 120 mm configurados
pela razão odometria/yaw real, é apenas uma hipótese para orientar medições.
Não deve ser gravado como novo parâmetro sem validação externa: escorregamento,
assimetria dos motores/rodas, erro de diâmetro e deriva da IMU também afetam a
comparação.

## Regras comuns aos ensaios

- Manter o robô no solo, com área livre e STOP acessível no dashboard.
- Registrar arquivo do firmware, perfil ativo, data, piso, carga, posição
  inicial, tensão antes/depois e identificação do CSV bruto.
- Não mudar bitola, diâmetro, frenagem, antecipações, velocidade ou perfil no
  mesmo ensaio. Cada rodada deve variar uma hipótese por vez.
- Usar sempre um método externo repetível para posição/ângulo (marcas no piso,
  régua/trena e referência angular); não validar o mapa exclusivamente com os
  próprios dados que alimentam esse mapa.
- Guardar todos os CSVs brutos. Repetições inválidas devem ser anotadas com o
  motivo, não removidas silenciosamente.

## Etapa 0 — Preservar baseline reproduzível

**Ações**

1. Fixar o commit/versão do firmware e compilar a V5 antes dos ensaios.
2. Arquivar os dois CSVs de 18/12 em uma pasta de resultados da V5, sem
   substituir os originais baixados.
3. Registrar a configuração vigente de controle: bitola 120 mm, roda 66 mm,
   antecipação da reta 20 mm, antecipação do pivô 3,7°, frenagem ativa 1400 µs
   por 60 ms, velocidades e rampas conforme `config.h`.
4. Confirmar leitura de bateria com multímetro e anotar tensão antes e depois
   do ensaio; usar a telemetria do ADC apenas como acompanhamento até confirmar
   sua calibração.

**Saída:** baseline identificável e recuperável, com código, parâmetros e
arquivos de dados associados.

## Etapa 1 — Calibrar a bitola efetiva de pivô

**Hipótese:** parte relevante da diferença entre `yawOdom` e `yawReal` vem da
bitola efetiva usada na cinemática do pivô.

**Ações**

1. Medir externamente a rotação real em pivôs isolados, nos dois sentidos, em
   piso e carga constantes. Fazer ao menos cinco medições por sentido.
2. Registrar para cada pivô ticks assinados das duas rodas, `yawAbs`,
   `yawReal`, tensão, sentido, tempo e ângulo externo medido.
3. Calcular a bitola efetiva pela relação entre diferença de deslocamento das
   rodas e ângulo externo. Comparar os resultados dos dois sentidos e procurar
   assimetria antes de alterar `DIST_RODAS_MM`.
4. Se o cálculo der valores diferentes por sentido ou grande dispersão,
   investigar escorregamento, montagem, diâmetros diferentes e sinal/escala dos
   encoders antes de adotar uma média.
5. Alterar a bitola apenas em uma branch/commit de experimento V5 e repetir
   pivôs. Manter o valor anterior anotado para reversão.

**Resultados preliminares (10 pivôs de 360°):** foram coletadas cinco
repetições válidas em cada sentido, sem USB conectado; uma tentativa anterior
com o cabo USB conectado foi descartada. A diferença média absoluta entre
`yawAbs` e `yawOdom` no corte foi **21,70° ± 0,39°** no sentido anti-horário e
**21,89° ± 0,45°** no horário (média ± desvio-padrão). A simetria e a baixa
dispersão sugerem um erro sistemático de escala geométrica, mas estes dados
sozinhos não isolam a bitola da escala longitudinal dos encoders/rodas. A
estimativa provisória de bitola efetiva é cerca de **112,7 mm**, frente aos
120 mm configurados; não alterar `DIST_RODAS_MM` antes das retas medidas da
Etapa 2. Telemetria filtrada: `telemetria_pivos_360_10_repeticoes_validas.csv`.

**Critério de saída:** erro médio e dispersão de ângulo externo versus
odometria diminuem em ambos os sentidos sem piora de retas ou fechamento.

## Etapa 2 — Separar calibração de retas e pivôs

**Ações**

1. Fazer retas isoladas de 500 mm em ida e volta, pelo menos cinco vezes cada,
   medindo fisicamente a distância final. Registrar ticks no corte e depois da
   estabilização para quantificar a inércia longitudinal.
2. Fazer pivôs isolados de 90° nos dois sentidos, com medição externa do yaw
   depois de o robô parar completamente.
3. Ajustar primeiro o diâmetro efetivo/escala longitudinal usando as retas.
   Depois, ajustar a bitola efetiva usando os pivôs. Não compensar erro angular
   alterando o diâmetro da roda.
4. Repetir reta e pivô após cada ajuste para verificar efeitos cruzados.

**Critério de saída:** erros de distância e ângulo documentados separadamente,
com repetibilidade suficiente para comparar mudanças posteriores. A meta
numérica deve ser definida antes da rodada formal, usando a dispersão observada
no baseline.

**Primeira medição em ré:** o comando diagnóstico `Reta 500 ré` foi adicionado
ao dashboard e ao firmware V5. A primeira execução percorreu **485 mm**, com
desvio lateral de cerca de **20 mm para a esquerda**; a telemetria registrou
rumo final +2,2° e divergência final IMU–odometria −0,3°. Em comparação, as
cinco medições para frente deram média de 489 mm e desvio lateral médio de
23,6 mm para a direita. A distância em ré é próxima da média para frente, mas
é uma única amostra; completar as quatro repetições em ré antes de quantificar
assimetria ou ajustar a escala.

**Segunda medição em ré:** novamente **485 mm**, com **10 mm para a esquerda**.
Rumo final +1,8° e divergência final IMU–odometria −0,8°. A média provisória
em ré permanece em 485 mm (n=2); o desvio lateral médio caiu para 15 mm à
esquerda. Manter o parâmetro atual até completar cinco repetições.

**Terceira medição em ré:** **480 mm**, desvio lateral de **15 mm para a
esquerda**; rumo final +2,6° e divergência final IMU–odometria +0,7°. A média
das três medições em ré é **483,3 mm**, com desvio lateral médio de 15 mm à
esquerda. Comparada aos 489 mm médios para frente, há uma diferença provisória
de cerca de 5,7 mm; completar mais duas medições antes de concluir assimetria
longitudinal.

**Quarta medição em ré:** **480 mm**, desvio lateral de **5 mm para a
esquerda**; rumo final +2,9° e divergência final IMU–odometria +0,4°. A média
das quatro distâncias em ré é **482,5 mm** (desvio-padrão amostral ≈2,9 mm),
com desvio lateral médio de 12,5 mm à esquerda. Falta uma repetição para
fechar a série de ré.

**Quinta medição em ré e resumo frente–ré:** **480 mm**, desvio lateral de
**20 mm para a esquerda**; rumo final +2,0° e divergência IMU–odometria −0,3°.
As cinco distâncias em ré foram 485, 485, 480, 480 e 480 mm: média **482 mm**
(desvio-padrão amostral ≈2,7 mm). Para frente, as cinco foram 490, 490, 490,
490 e 485 mm: média **489 mm** (≈2,2 mm de desvio-padrão). Neste ensaio, a
marcha a ré percorreu em média **7 mm menos** que a frente. As distâncias são
medições visuais em centímetros/meio centímetro, então a diferença merece
repetição com referência mais precisa antes de atribuí-la aos motores ou
calibrar a escala. Os desvios laterais médios reportados foram 23,6 mm à
direita para frente e 14 mm à esquerda em ré. Não alterar escala ou ganhos
com base apenas nesta série.

**Ressalva geométrica sobre a comparação frente–ré:** as distâncias foram
medidas pela roda esquerda do robô nos testes para frente e pela roda direita
nos testes em ré. Como o chassi foi girado 180°, trata-se da mesma roda física
no referencial fixo da folha. A projeção do deslocamento lateral sobre a
distância total altera o comprimento em menos de 1 mm, mas a rotação final do
chassi desloca longitudinalmente essa roda em relação ao centro do eixo. Com
bitola nominal de 120 mm e rumos finais médios de −3,18° para frente e +2,30°
em ré, o deslocamento da roda de referência é aproximadamente +3,3 mm para
frente e −2,4 mm em ré, no eixo fixo do percurso. Isso pode explicar cerca de
5,7 mm dos 7 mm de diferença observada. Corrigindo grosseiramente para o centro
do eixo, as médias ficam próximas de **486 mm para frente** e **484 mm em ré**;
o resíduo de ~1–2 mm é menor que a resolução visual informada. A inversão do
desvio lateral no referencial da folha também é compatível com a rotação de
180° do chassi e, sozinha, não descarta uma causa mecânica fixa ao robô.
Repetir as cinco medições não é necessário para explicar a diferença atual;
para uma comparação quantitativa posterior, medir o centro do eixo ou a média
das posições das duas rodas no início e no fim.

**Feedforward individual por motor aplicado:** a curva de 16/11/2026 em
`pid_controller.h` tinha estes pares PWM→RPM a 50 µs: M1 esquerdo
0/0/3,9/30,2/60,0/81,2/98,7/111,9 e M2 direito
0/0/0/39,8/70,1/92,1/107,1/119,2, para 1500…1850 µs. Antes, o controlador
usava a média das curvas nos dois PIDs. Agora cada PID interpola a curva do
próprio lado. Para 55 RPM alvo no solo (68,75 RPM na curva sem carga com fator
0,80), o feedforward estimado passa a ~**1721 µs para M1** e ~**1698 µs para
M2**, compensando a assimetria observada sem alterar os ganhos de sincronismo.
Compilação aprovada e firmware gravado em COM4. A curva só foi medida para
PWM de avanço; em ré o código usa a hipótese de simetria em torno do neutro,
que ainda precisa de ensaio individual de PWM/RPM em ré. Próximo ensaio em
solo deve comparar deriva e ticks por roda depois da alteração, com bateria e
piso equivalentes e referência pelo centro do eixo.

**Amostra inicial em solo:** uma reta nominal de 500 mm percorreu cerca de
**490 mm** (49 cm), com desvio lateral aproximado de **15 mm para a direita**.
Na telemetria, a divergência IMU–odometria angular foi pequena (−0,6° no corte,
−0,3° após a inércia), embora o rumo final tenha ficado em −3,1°. A escala
longitudinal observada é 0,98; se confirmada em repetições, requer fator de
correção aproximado de 500/490 = **1,020** (equivalente a diâmetro efetivo de
cerca de 67,35 mm partindo dos 66 mm configurados). É uma única medição visual,
portanto não alterar ainda o diâmetro nem a bitola. Repetir a partir de uma
marca inicial fixa, em ida e volta, e medir também o ponto final lateral.

**Segunda amostra:** novamente **490 mm** para o alvo de 500 mm, com desvio
lateral de aproximadamente **25 mm para a direita**. A telemetria marcou rumo
final de −4,5° e divergência final IMU–odometria de aproximadamente 0,0°. As
duas distâncias repetidas reforçam a hipótese de escala longitudinal cerca de
2% baixa; a variação lateral, apesar da divergência angular estimada pequena,
requer mais amostras e conferência do alinhamento mecânico/medição externa.
Não corrigir a escala ainda: completar as repetições em ida e volta.

**Terceira amostra:** novamente cerca de **490 mm**, com **28 mm para a
direita**. O rumo final foi −2,9°, e a divergência final IMU–odometria foi
−0,2°. O erro de distância permanece consistente (média das três medidas
visuais: 490 mm), enquanto o desvio lateral crescente pede verificar se cada
ensaio parte com o chassi alinhado à mesma direção e se a medição é feita entre
o mesmo ponto do chassi/rodas.

**Quarta amostra:** novamente **490 mm**, desvio lateral de cerca de **20 mm
para a direita**. Rumo final de −3,0° e divergência final IMU–odometria de
+0,4°. Nas quatro amostras, a distância visual ficou em 490 mm (amplitude
observada 0 mm, limitada à resolução informada em centímetros); os desvios
laterais foram 15, 25, 28 e 20 mm à direita. A média lateral é 22 mm, com
variação que recomenda manter as medições de rumo e posição referenciadas pelo
mesmo ponto do chassi.

**Quinta amostra:** **485 mm**, com **30 mm para a direita**; rumo final −2,4°
e divergência final IMU–odometria +0,8°. Nas cinco passagens no mesmo sentido,
a distância média observada foi **489 mm** (desvio-padrão amostral ≈2,2 mm),
ou **2,2% abaixo** dos 500 mm nominais. Desvio lateral médio: **23,6 mm à
direita**. A repetibilidade sustenta investigar escala longitudinal, mas os
valores ainda são medições visuais e todas as corridas foram no mesmo sentido;
confirmar com as cinco medições no sentido oposto antes de calibrar.

## Etapa 3 — Completar os registros de cada segmento

**Ações**

1. Estender a telemetria/gravador V5 para registrar no evento de término do
   segmento: ticks no corte, ticks estabilizados, tempo de segmento, yaw no
   corte, yaw após estabilização, inércia do segmento e tensão da bateria.
2. Manter `yawAbs`, `yawOdom`, `yawReal` e `diverg`, mas documentar claramente
   que `diverg` atual é diferença no rumo de corte e não erro final de pose.
3. Fazer o logger CSV e o replay preservarem os novos campos; atualizar testes
   de formato/ordem de colunas para firmware, dashboard e ferramentas.
4. Confirmar que o dump ainda cabe nos buffers e que não bloqueia o laço de
   controle ou o watchdog.
5. Usar uma rodada de reta e pivô isolados para validar os dados antes de
   executar um quadrado completo.

**Critério de saída:** cada segmento possui começo, corte e condição final
identificáveis no CSV; os testes automatizados garantem o esquema e o firmware
compila.

## Etapa 4 — Corrigir o progresso no dashboard

**Ações**

1. Rastrear por que `g_ladoAtual` é incrementado para 5 antes de o estado mudar
   para `CONCLUIDO`.
2. Definir a apresentação desejada: durante movimento, mostrar lados de 1 a 4;
   ao concluir, mostrar `CONCLUÍDO` sem uma fração impossível “5 de 4”.
3. Corrigir a apresentação no dashboard ou o dado publicado pelo firmware,
   preservando a contagem interna necessária à máquina de estados.
4. Adicionar teste do JavaScript ou teste de serialização para os estados
   `AGUARDO`, lados 1–4 e `CONCLUIDO`.

**Critério de saída:** teste automatizado e verificação visual confirmam que a
interface não exibe lado acima do total ao terminar, sem alterar a sequência
de movimento.

## Etapa 5 — Repetições controladas e comparação

**Ações**

1. Após concluir as calibrações e o registro, executar cinco quadrados por
   condição, alternando a ordem quando comparar duas condições (por exemplo
   bateria antiga/nova, ou parâmetros baseline/calibrados).
2. Manter piso, carga, ponto inicial e procedimento iguais. Registrar a tensão
   sob carga e invalidar explicitamente ensaios com colisão, levantamento do
   robô, bateria fora da faixa ou erro de telemetria.
3. Comparar medianas e dispersão de: erro de cada reta, ângulo real de cada
   pivô, fechamento físico, fechamento do mapa, `yawReal-yawOdom`, tempo e
   tensão. Reportar valores individuais e CSVs, não apenas a média.
4. Só declarar melhora quando o efeito superar a variação observada no próprio
   conjunto de repetições.

**Critério de saída:** relatório comparativo reproduzível e decisão explícita
de manter ou reverter cada parâmetro testado.

## Etapa 6 — Avaliar S-Curve como experimento separado

Esta etapa vem depois da calibração de roda/bitola e do registro por segmento.
O firmware V5 atualmente usa o perfil trapezoidal; o material anterior de
simulação S-Curve não substitui validação física da V5.

**Ações**

1. Integrar o seletor de perfil na V5 mantendo o trapezoidal como modo de
   referência e testando primeiro o mesmo smoothstep documentado.
2. Não mudar simultaneamente rampas, velocidades, frenagem ou antecipações.
3. Comparar A/B com cinco execuções por perfil, alternadas, registrando
   aceleração estimada, RPM, tempo, erro de distância, yaw por pivô, fechamento
   físico e indícios de escorregamento.
4. Se o smoothstep aumentar escorregamento ou erro, testar em outra rodada uma
   variante jerk-limited com pico de aceleração limitado e rampas recalculadas.
5. Manter o modo trapezoidal como padrão até haver evidência física de ganho.

**Critério de saída:** aceitar S-Curve somente se reduzir vibração/escorregamento
ou erro angular sem exceder as metas previamente definidas para distância e
tempo. A simulação não conta como homologação em solo.

## Ordem recomendada e dependências

```text
Baseline e dados
       ↓
Medições externas de pivô ──→ bitola efetiva
       ↓                           ↓
Medições de reta ───────────→ escala longitudinal
       ↓                           ↓
Telemetria de corte/final e dashboard corrigido
       ↓
Repetições controladas dos parâmetros calibrados
       ↓
A/B separado do perfil S-Curve
```

Não combinar a etapa de S-Curve com calibração de bitola, escala ou frenagem:
isso impediria atribuir o resultado à variável responsável.

## Registro das decisões

Após cada etapa concluída, atualizar este plano com data, commit do firmware,
parâmetros testados, tabela de resultados, links para os CSVs brutos e decisão
(aceito, rejeitado ou inconclusivo). Atualizar `docs/DIARIO_ENGENHARIA.md`,
`docs/INICIO_V5.md` e `TODO.md` quando os resultados mudarem o estado oficial
ou os parâmetros recomendados da V5.
