# Análise do Estado Atual e Desdobramentos Futuros — robo2wd

> Documento de consulta gerado em 30/12/2026 a partir da leitura do repositório
> (código, testes, `README.md`, `TODO.md`, `docs/` e histórico Git).
> Não altera firmware nem parâmetros.

## 1. O que o projeto é hoje

Robô móvel diferencial 2WD sobre ESP32-D0WD-V3 que executa um quadrado de
500 mm por lado com pivôs de 90° guiados por IMU, com telemetria
Wi-Fi/WebSocket, dashboard embarcado e ponte ESP-NOW.

Base de hardware em periféricos nativos (MCPWM, PCNT, I2C), FSM não-bloqueante
com WDT, PID com feedforward, testes nativos em C++ sobre os headers reais,
testes Python das ferramentas e CI que compila firmware + gateway.

## 2. Maturidade por área

| Área | Estado |
|---|---|
| Cinemática e odometria | Calibrada: bitola `111.9 mm`, roda `66 mm`, PPR 4320. Odometria diverge da IMU em ~6° no quadrado (causa não isolada). |
| Controle de movimento | Homologado em solo. Melhor resultado V5: pivôs média `90,19°`, `yawReal 356,67°`, feedforward individual por motor, `PIVO_ANTECIPACAO_GRAUS = 5,7°`. |
| Frenagem ativa | Ativa e calibrada (`1400 µs / 60 ms`, espelhada no pivô). |
| Bateria | ADC + divisor calibrado, telemetria `vbat`, corte em `6,6 V`, aviso em `7,0 V`. Compensação dinâmica do feedforward por tensão ligada desde 29/12 (`COMPENSACAO_VBAT_ATIVA = 1`). |
| Fusão sensorial | Filtro complementar 1D em modo sombra (`FUSAO_SENSORIAL_ATIVA = 0`). A/B 3×3 de 29/12 indicou IMU pura melhor (`\|erro\|` 1,93° vs 7,01°). |
| Telemetria e logging | WebSocket 20/2 Hz, ESP-NOW, gravador em RAM, dump serial/WS, logger Python com replay. Resumo por segmento (`SEG`, 15 colunas) implementado em 25/12. |
| Testes | 16 + 17 + testes de fusão/gravador nativos, ~20 Python, CI verde no último commit. |

## 3. Pontos de atenção no estado atual

1. **Trabalho não commitado há vários dias.** Resumo por segmento (Etapa 3) e
   ajuste do dashboard (Etapa 4) estão no working tree (`telemetry_recorder.h`,
   `robo_ws_logger.py`, `test_recorder.cpp`, `test_ferramentas.py`,
   `PLANO_MELHORIAS_TESTES_MOVIMENTO_V5.md`), junto com `test_dashboard.py`
   **não rastreado** (fora do CI), três pastas de logs em `robo_monitor/logs/`
   e `docs/.obsidian/` + `docs/Inicio.md` (vault do Obsidian) não rastreados.
2. **Etapa 3 nunca foi validada no solo.** Falta gravar e rodar uma reta/pivô
   isolado para conferir os CSVs `*_segmentos.csv`.
3. **Etapas 1, 2 e 5 do plano continuam pendentes de medição física.** A série
   de retas em ré está completa (5 medidas: 482 mm médio vs 489 mm à frente),
   mas a correção geométrica sugere que a diferença é quase toda explicada pela
   rotação final do chassi — falta o veredito escrito.
4. **Experimentos recentes têm confundidores.** O A/B de fusão foi 3 com fusão
   seguidos de 3 sem (ordem fixa, bateria descarregando); o teste de compensação
   Vbat foi 1 quadrado sem carga e 1 com carga, mudando aderência dos pneus e
   inércia dos pivôs ao mesmo tempo. Nenhum dos dois isola a variável testada.
5. **Documentação defasada em relação ao código.** `README.md` ainda destaca
   atualizações de 27/11 e não menciona `battery_monitor.h`,
   `FUSAO_SENSORIAL_ATIVA`, compensação Vbat nem o resumo por segmento. O
   resumo do `TODO.md` é de 27/12 ("recarregar a bateria") quando já houve testes
   em 28 e 29/12; o item de proteção de baixa tensão já está atendido. Há três
   formatos de CSV convivendo (16/17/19 colunas).
6. **Acoplamentos físicos conhecidos:** `CURVA_FATOR_CARGA = 0,80` é constante;
   a curva de feedforward só foi medida para avanço (ré assume simetria); a
   divergência IMU × odometria (~6–9°) não foi decomposta entre bitola, escala,
   escorregamento e bias; o comentário de `PIVO_ANTECIPACAO_GRAUS` em `config.h`
   ainda defende 3,7° enquanto o valor vigente é 5,7°.

## 4. Desdobramentos futuros

### Curto prazo — fechar e consolidar o que já existe

1. **Commitar e validar a Etapa 3/4.** Rodar `python tests/native/rodar.py` e
   `python -m unittest discover -s tests/python`, gravar, executar reta e pivô
   isolados e conferir `*_segmentos.csv` contra o dump. Rastrear
   `test_dashboard.py` para entrar no CI. Decidir o destino de `docs/.obsidian`,
   `docs/Inicio.md` e das pastas de logs.
2. **Fechar a Etapa 2 com veredito escrito.** Repetir as medições de reta com
   referência no centro do eixo e resolução melhor que 5 mm; decidir se a escala
   longitudinal fica em 66 mm ou muda.
3. **Repetir os dois A/B com desenho correto.** Alternar condições (A-B-A-B-A)
   controlando bateria/piso/carga. Para a fusão, testar pesos diferentes de
   `pesoOdom` e usar `yawOdom` só como correção lenta.
4. **Sincronizar a documentação.** Atualizar `README.md` e `TODO.md`, corrigir o
   comentário de `PIVO_ANTECIPACAO_GRAUS` e unificar o esquema de CSV.

### Médio prazo — robustez e capacidade de missão

5. **Missões parametrizáveis.** Evoluir o protocolo (`start`/`Reta 500`/
   `Pivô 90`) para listas de segmentos/waypoints enviadas pelo dashboard ou pelo
   logger Python, com resumo por segmento no gravador.
6. **Calibração persistente e auto-calibração.** Gravar fatores em NVS e criar
   rotina automática que executa retas/pivôs de teste e sugere os valores ótimos,
   em vez de editar `config.h` e recompilar.
7. **Compensação de carga e envelhecimento da bateria.** Estender a compensação
   Vbat a um observador que adapte `CURVA_FATOR_CARGA` pela tensão sob carga;
   adicionar monitoramento de corrente, se houver sensor.
8. **Controle de trajetória contínua.** Pure Pursuit/Stanley sobre pose
   `(x, y, θ)` com waypoints, substituindo a alternância discreta RETA/PIVO.
   Maior valor como evolução, mas exige refatorar a FSM.
9. **Endurecer a telemetria.** Migrar o envio WebSocket para fila + task
   dedicada, limitar clientes, revisar o buffer volátil do gravador e o
   `snprintf` do dump.

### Longo prazo — novos horizontes de estudo

10. **Navegação com percepção.** Usar o GPIO 23 livre e o I2C para ToF/
    ultrassônico; ler o acelerômetro da BMI160 (já configurado, nunca usado pelo
    firmware) para EKF 2D ou detecção de impacto/levantamento.
11. **Gêmeo digital e HIL/SIL.** Simulador da planta (motores + atrito + IMU)
    usando CSVs e testes nativos para testar ganhos, S-Curve e fusão antes do
    solo.
12. **Porte de core e dívida de plataforma.** O core está travado em
    `esp32:esp32@3.1.2` por estouro de DRAM; migração dedicada (reduzir buffers
    estáticos, mover assets para flash/SPIFFS, revisar `chartjs_asset`).
13. **Integração com ROS 2 / laboratório.** Transformar o gateway ESP-NOW em nó
    ROS 2 (ou publicar MQTT) para localização, fusão multi-sensor e comparação
    com simulação.

## 5. Sugestão de ordem

1. Consolidar (itens 1–4): commit, validação física do logging, veredito da
   escala e A/Bs limpos.
2. Capacidade de missão (5–7): retorno imediato em produtividade de ensaios.
3. Trajetória contínua (8) e percepção/simulação (10–13), depois de resolver as
   duas incertezas abertas (escala longitudinal e origem da divergência
   IMU × odometria).
