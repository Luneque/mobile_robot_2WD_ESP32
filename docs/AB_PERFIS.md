# A/B de perfis de velocidade — protocolo de banco (M3)

Compara o perfil trapezoidal atual (braço 0) com o S-curve smoothstep (braço 1),
só o perfil mudando. O objetivo é decidir se o S-curve troca ganho real
(jerk/patinagem/resíduo) por custo (pico de aceleração) — a simulação não
mede atrito, derrapagem nem o comportamento do motor.

## Hipótese e métrica primária

Escrever antes de rodar, em uma frase. Exemplo:

> O S-curve reduz o resíduo de pivô de ~2° para menos de 1,5° sem piorar o
> erro de lado em mais de 5% nem o tempo em mais de 3%.

Métrica primária: o que a hipótese nomeia (resíduo de pivô, ou erro de lado
se a hipótese for sobre reta). As demais são secundárias e não podem ser
usadas para reabrir a hipótese depois do resultado.

## Braços

| Braço | Perfil | Como obter |
| :--- | :--- | :--- |
| 0 | Trapezoidal (atual) | build com `PROFIL_VELOCIDADE 0` (default) |
| 1 | S-curve (smoothstep) | build com `PROFIL_VELOCIDADE 1` |

Mesma fonte, mesmas velocidades, rampas (50/60 mm, 10/15°), antecipações
(`RETA_ANTECIPACAO_MM`, `PIVO_ANTECIPACAO_GRAUS`), frenagem, loop de 20 ms e
demais parâmetros. Só `PROFIL_VELOCIDADE` muda. Registrar o modo, o tamanho do
bin e a tensão de bateria de cada braço.

## Antes de rodar

- Robô **no solo** (nunca suspenso): o pivô cai no fallback de ticks e a
  comparação fica sem sentido.
- Ponto de partida marcado; quadrado pequeno (300–500 mm) ou um pivô único de
  90°, conforme a hipótese.
- Mesmo piso, mesma carga/bateria (registrar tensão; se cair muito, repetir).
- E-stop disponível; bateria acima do corte (proposto: 7,0 V; abaixo disso,
  anular a execução e repetir).
- Confirmar que o firmware usa o modo esperado (o boot imprime o perfil ativo).

## Desenho das execuções

- Alternar A-B-A-B (ou blocos aleatorizados) para cancelar deriva; N=5 por
  braço (10 execuções), mesmo comando e mesmo ponto de partida em cada par.
- Uma variável por execução: só o perfil. Não juntar antecipação, frenagem
  outra nem bateria diferente no mesmo par.
- Execução inválida (batida, robô levantado, evento de deslizamento, bateria
  abaixo do corte): repetir e registrar o motivo no CSV. Não descartar em
  silencio.

## Métricas por execução

- Primária: ângulo real de pivô pelo método já usado para medir o resíduo de
  ~2° (não o IMU congelado no corte), ou erro de lado (mm do ponto final até
  a meta, com fita/método fixo).
- Secundárias: tempo do segmento (s), pico de RPM, divergência IMU×odom
  (indício de deslizamento; usar a coluna `diverg` do dump ou
  `yawReal - yawOdom`), ruído/vibração, estalos ou comportamentos anormais.
- Manter os dumps/logs brutos de cada execução (o CSV aponta o arquivo em
  `dump`).

## Critérios propostos (confirmar antes de rodar)

- Pivô: mediana de braço 1 < 1,5° (de ~2° no atual), sem piora do erro de lado.
- Reta: erro de lado não piorar ~5% e tempo não piorar ~3%.
- Pico de RPM não acima do alvo + 10%; divergência dentro da dispersão do
  braço 0; nenhum evento de deslizamento novo.
- N=5: diferenças dentro da dispersão são inconclusivas — reportar efeito e
  sobreposição, não só médias.

## Registro

Ferramenta (somente biblioteca padrão): `ferramentas/ab_perfis.py`.

```
python3 ferramentas/ab_perfis.py init dados/ab_perfis.csv
python3 ferramentas/ab_perfis.py add dados/ab_perfis.csv --pair 1 --arm 0 \
    --type pivo --target 90 --battery 8.10 --time 1.62 --pivot 92.3 --rpm 21 \
    --div 2.1 --dump dump_001.txt --notas "ok"
python3 ferramentas/ab_perfis.py resumo dados/ab_perfis.csv
```

Colunas: `run, pair, arm, type, target, battery_v, time_s, final_error_mm,
pivot_deg, peak_rpm, imu_odom_div_deg, dump, notes`. O `run` é numerado
automaticamente; `pair` é o par A-B (1..N), `arm` é 0 ou 1. Exemplo de linha:

```
1,1,0,pivo,90,8.10,1.62,,92.3,21,2.1,dump_001.txt,ok
2,1,1,pivo,90,8.09,1.63,,91.4,21,1.6,dump_002.txt,ok
```

O `resumo` mostra mediana/desvio por braço e a diferença braço 1 − braço 0 por
par; N<5 avisa. A ferramenta não decide — a decisão é humana, com a dispersão
em mãos.

## Análise e decisão

- Mediana e dispersão por braço; pareamento por ordem de execução; efeito e
  sobreposição. Com N=5, diferenças dentro da dispersão = inconclusivas.
- Comparar com os critérios definidos. Se a primária não se mover, a hipótese
  foi falsificada: não mexer em outra variável na mesma bateria.
- Registrar em `docs/PERFIS_VELOCIDADE.md` e no TODO a tabela, a decisão
  (qual perfil fica default) e as incertezas; manter o outro braço disponível
  para uma repetição.

## Segurança

Robô no solo, e-stop, quadrado pequeno, bateria monitorada, nunca rodar
suspenso. Parar imediatamente em deslizamento, esforço anormal ou ruído fora
do habitual.