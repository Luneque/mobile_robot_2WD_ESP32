# Perfil de velocidade: trapezoidal atual vs S-curve

Status: plano aprovado em 16/12/2026; **M1 e M2 concluídos em 16/12/2026** (resultados abaixo). M3 (banco) pendente.
Registra o item 17 do TODO (P2) em versão detalhada.

## 1. Objetivo

Comparar o perfil de velocidade atual (rampa linear em distância) com um perfil
em S (suavizado de aceleração; a versão do M1 é smoothstep, e jerk-limited é
variante posterior) nos movimentos de reta e pivô, e decidir se o S-curve
reduz o resíduo angular de ~2° por pivô e a derrapagem na partida/parada
sem piorar tempo de trajeto ou erro de posição.

Não é um objetivo de "ficar mais rápido". É reduzir choque de torque e
instabilidade na transição, mantendo a cinemática validada.

## 2. Perfil atual (fato de código)

- `calcularRPMPerfilReta()` e `calcularRPMPerfilCurva()` em
  `firmware_robo2wd_v4/firmware_robo2wd_v4.ino` (linhas ~181 e ~205), que
  chamam o gerador de `robo_matematica.h`; antes eram `calcularRPMTrapezoidalReta/Curva` inline no `.ino`.
- Constantes em `firmware_robo2wd_v4/config.h` (~165-186):

| Perfil | v0 → v1 | Rampa de acel. | Rampa de desacel. |
| :--- | :--- | :--- | :--- |
| Reta | 20 → 55 RPM | 50 mm | 60 mm |
| Pivô | 12 → 20 RPM | 10° | 15° |

- O perfil é calculado a cada loop (50 Hz, `CONTROL_LOOP_MS = 20`) a partir
  dos ticks: RPM alvo = f(progresso). Não é aceleração constante — é linear
  em distância, o que produz aceleração variável e **degraus nas bordas das
  rampas** (e no salto 0 → 20 RPM no início): jerk infinito nesses pontos.
- Contexto: antecipação de 20 mm (reta) / 3,7° (pivô), frenagem ativa de
  60 ms (1400 µs), ~2° de resíduo angular por pivô, pico de ~60 RPM no solo
  contra alvo de 55 RPM.
- Cinemática: roda 66 mm, 4320 ticks/rev → ~0,048 mm/tick; 500 mm ≈ 10417
  ticks; 55 RPM ≈ 190 mm/s.

### Estimativa de aceleração (analítica, com as constantes atuais)

Para a mesma distância de rampa, uma curva em S não reduz a aceleração média:
mantém a média e sobe ~10–25% no pico. Valores de referência (m/s²):

| Trecho | Atual (linear) | Smoothstep |
| :--- | :--- | :--- |
| Reta 20→55 em 50 mm | ~0,46 | ~0,52 |
| Pivô 12→20 em 10° (5,8 mm) | ~0,33 | ~0,41 |

As descidas são menores (~0,13–0,14 m/s²). São estimativas para dimensionar o
teste; o M1 confirma por simulação. Consequência: se o problema fosse pico de
torque, a solução seria S-curve jerk-limited com rampas mais longas (mais
tempo), não a mesma geometria.

## 3. Desenho proposto

1. **Extrair a geração do perfil** para `robo_matematica.h` (hoje no `.ino`),
   com assinatura compatível: entrada (v0, v1, distância/ângulo, progresso)
   → RPM alvo. Isso habilita testes nativos e simulação sem hardware.
2. **Dois perfis atrás de uma mesma interface:**
   - `trapezoidal`: comportamento idêntico ao atual (baseline).
   - `S-curve`: smoothstep primeiro (mesmas rampas); jerk-limited de 7
     segmentos só se o bench justificar.
3. **Config opcional** `PROFIL_VELOCIDADE` (0 = atual, 1 = S-curve) em
   `config.h`. Começar compile-time; troca em runtime depois, se o A/B exigir
   alternar sem regravar.
4. **Não alterar** antecipação (`RETA_ANTECIPACAO_MM`, `PIVO_ANTECIPACAO_GRAUS`)
   nem frenagem (`FRENAGEM_*`) nos testes do perfil — variáveis independentes.
5. **Telemetria**: `rpmAlvo` deve refletir o perfil ativo (já é o caso;
   manter coerente no CSV/dashboard).

## 4. Plano de execução

### M1 — Simulação e testes nativos (sem hardware)

- Gerador de perfil com os dois modos + testes de unidade: extremidades
  (0 / v máx), monotonicidade, teto de velocidade, continuidade, movimento
  curto (menor que a soma das rampas, normalização), pivô em graus.
- Simulação de um lado de 500 mm e um pivô de 90°, com lag de 1ª ordem do
  motor e quantização do loop de 20 ms; slip opcional como cenário.
- Métricas: tempo, erro final ideal, a_max, jerk, overshoot.
- Critério: S-curve estável, sem overshoot, tempo comparável; confirma as
  estimativas da seção 2.

**Resultado do M1 (16/12/2026):** gerador em `robo_matematica.h`
(`PerfilForma`, `formaRampa`, `calcularRPMPerfil` com normalização de
movimento curto) e `tests/native/test_perfil.cpp` (22 asserções, incluindo
a regressão do modo trapezoidal contra a fórmula antiga). Simulação com lag
de 0,12 s e loop de 20 ms, partindo de v0 (o salto 0→v0 fica fora, decisão 2):

| Caso | Perfil | Tempo | Sobra | Pico de a |
 | :--- | :--- | :--- | :--- | :--- |
| Reta 500 mm | atual | 2,98 s | 1,0 mm | 301 mm/s² |
| Reta 500 mm | S-curve | 3,00 s (+0,7%) | 1,2 mm | 379 mm/s² (+26%) |
| Pivô 90° | atual | 1,48 s | 0,0° | 113 mm/s² |
| Pivô 90° | S-curve | 1,50 s (+1,4%) | 0,9° | 122 mm/s² (+8%) |

O S-curve elimina o degrau de derivada na coxinha (testado) e o custo é
≈ +26% de pico de aceleração na reta e +8% no pivô, com tempo praticamente
igual. O ganho real (jerk, patinagem, resíduo) é do banco, não da simulação.

### Resultado do M2 (16/12/2026)

- `config.h`: `PROFIL_VELOCIDADE` (0 = trapezoidal/atual, 1 = S-curve).
- `.ino`: as duas funções antigas viraram wrappers do gerador
  (`calcularRPMPerfilReta/Curva`), com a seleção de modo em `perfilAtivo()`;
  o pivô continua convergindo ticks → graus e usando `ANGULO_CURVA_GRAUS` como
  total (mesma semântica de antes). Boot imprime o modo ativo; telemetria
  reporta `rpmAlvo` do perfil ativo.
- Builds verificados com partição custom (29%): modo 0 = 1.156.600 B;
  modo 1 = 1.156.708 B (+108 B). RAM igual (119.140 B).
- O default continua **0** (trapezoidal) até o A/B do M3 escolher o S-curve.
- Testes nativos e Python verdes.
- Protocolo, template de registro e ferramenta: `docs/AB_PERFIS.md` e
  `ferramentas/ab_perfis.py` (`init`/`add`/`resumo`).

### M3 — Banco A/B

- Mesmo piso e bateria (registrar tensão), quadrado pequeno (300–500 mm),
  N=5 por perfil alternando A-B-A-B para cancelar deriva, robô no solo.
- Uma variável por vez: só o perfil muda.
- Métricas: tempo por lado, erro final (mm), ângulo real de pivô (°), pico
  RPM, divergência IMU×odom (indício de deslizamento), ruído/vibração.
- Critérios propostos (a confirmar com o usuário): residual de pivô abaixo
  de ~1,5° (de ~2°), erro de lado não piorar ~5%, tempo não piorar ~3%,
  sem novo slip.

### M4 — Ajuste e decisão

- Se necessário, reajustar rampas/jerk; escolher o default; atualizar
  README/DIARIO/TODO e este doc com resultados.

## 5. Riscos e hipóteses

- O lag do PID (50 Hz) significa que jerk do alvo não é jerk real; a
  simulação deve incluir o lag para não superestimar o suavizado.
- Pico de torque pode subir 10–25% com o S-curve na mesma geometria; risco
  de mais patinagem, não menos.
- As rampas de pivô são curtas (10°/15° = 5,8/8,6 mm de arco): pouco folga
  para um S-curve jerk-limited sem esticar o movimento.
- O resíduo de ~2° pode não ser jerk (pode ser antecipação/frenagem/bitola).
  O M3 precisa poder falsificar essa hipótese: se o S-curve não mover o
  resíduo, a causa está em outro lugar.
- Bateria/piso/carga mudam o comportamento; bancada com bateria fraca não
  valida. Rodar com robô no solo (regra já estabelecida).

## 6. Decisões pendentes

1. Resolvido no M1: smoothstep com as mesmas rampas (menor risco, isola o
   formato). Jerk-limited com rampas recalculadas fica como variante (M4).
2. Manter o piso de 20/12 RPM ou começar a partida de 0 com piso inferior
   (mexe em estol; seria teste separado).

## 7. Referências

- TODO.md, item 17 ([P2]).
- `config.h`: constantes de perfil, antecipação e frenagem.
- `firmware_robo2wd_v4.ino`: `calcularRPMPerfilReta/Curva` e o loop.
- `docs/DIARIO_ENGENHARIA.md`: histórico de pivôs e resíduo (~2°).