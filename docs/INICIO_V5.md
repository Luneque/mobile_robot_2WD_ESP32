# Início da Versão 5

## Estado de partida

A V5 começa a partir do código da V4 que foi compilado, gravado no robô e
validado com um percurso quadrado em 18/12/2026. A cópia de referência está em
`legacy/firmware_robo2wd_v4/`; o desenvolvimento ativo fica em
`firmware_robo2wd_v5/`.

A cópia V5 preserva a lógica de movimento validada na V4, incluindo frenagem,
compatibilidade com ESP32 Arduino Core 3.1.2 e WebSocket na porta 81. A V5
também alinha o dump do gravador ao esquema atual do logger, acrescentando a
coluna `yawReal`. O servidor e o dashboard usam a mesma porta WebSocket, coberta
por teste automatizado. O nome da pasta/sketch e os identificadores de versão
também mudam para V5. A V4 arquivada não deve receber novas alterações.

A V5 foi compilada e passou nos testes Python e nativos após a integração com
`origin/main`. Em 22/12/2026, a V5 com feedforward individual por motor foi
gravada/verificada pela COM4 e concluiu um quadrado iniciado no dashboard, sem
USB conectado durante o movimento. Os resultados e limites desta validação
estão em `DIARIO_ENGENHARIA.md` e
`PLANO_MELHORIAS_TESTES_MOVIMENTO_V5.md`.

No mesmo dia, com a fiação firme, o **feedforward individual por motor**
(`CURVA_RPM_M1/M2`) foi reativado em `pid_controller.h` e reduziu o erro pela
metade (`gyroBias = 0,002 °/s`, bateria `7,49–7,55 V`): retas `-0,46°` a
`-1,66°` (soma `-4,09°`), pivôs `89,75°–90,41°` (média `90,19°`),
`yawReal = 356,67°`, `yawOdom = 348,53°` e divergência no corte `-8,02°`. Essa
é a configuração vigente da V5.

Em 28/12/2026, após recarregar a bateria e **refazer fios soltos da fiação**,
`sync_corr` foi restaurado para o **`+=` original** da V4/V5. No quadrado via
WebSocket (bateria `7,62–7,65 V`), todas as retas e pivôs voltaram a alinhar
entre IMU e odometria: retas `-1,76°` a `-2,53°` (IMU) vs `-1,79°` a `-2,26°`
(odom), pivôs `90,86°–91,54°` (IMU), `yawReal = 356,92°` e `yawOdom = 350,86°`
(diferença final `real − odom = +6,06°`).

Em 30/12/2026, o **item 9 do plano de médio prazo** endureceu a telemetria e o
canal de comandos: `fila_comandos.h` substituiu o slot único
`_newCommand`/`_lastCmd` por uma fila FIFO compartilhada entre WebSocket e
ESP-NOW, com STOP em flag prioritária que limpa comandos anteriores; o dump
remoto passou a ser enfileirado linha a linha pelo `loop()` e transmitido pela
tarefa de rede (WebSocket ou ESP-NOW); o WebSocket ganhou limite de 3 clientes
(`MAX_WS_CLIENTS`) e a tarefa de rede publica contadores de descarte/truncamento/
recusa e pico de pilha a cada 60 s no Serial. O firmware foi gravado pela COM4
e, sem cabo, os testes via WebSocket validaram limite de clientes, rajada
`start`+`stop`, dump completo e recusas durante o dump. O **quadrado completo**
(`robo_monitor/logs/quadrado_20261230_181204/`) terminou em `CONCLUIDO` aos
21,65 s: retas de 499,2–500,5 mm, pivôs de 89,4°–91,1°, `yawReal = 350,8°`
(erro −9,2°), divergência final −22,6° e fechamento estimado ~54,5 mm; o dump
trouxe 413 linhas `REC` e 8 `SEG` (status 0). Também em 30/12/2026 o enlace
ESP-NOW foi validado pelo gateway (COM5): telemetria JSON válida em CSV,
comandos em unicast com ACK (5/5 `start`/`stop`), dump com `SEG` e replay,
busca automática de canal no gateway e `WIFI_PS_NONE` no robô. O quadrado
completo via ESP-NOW terminou em `CONCLUIDO` em 20,98 s: retas 499,3–500,6 mm,
pivôs 90,2°–90,8°, `yawReal` final 353,18° (erro −6,82°), dump com 388 `REC`
+ 8 `SEG` em 42,07 s e replay OK (`robo_monitor/logs/quadrado_espnow_20261230_185354/`).
Compilação: 1.164.660 B de flash (88%) e 124.552 B de RAM (38%); 5 suítes
nativas e 38 testes Python verdes (1 skip). Próximo passo do plano: item 5
(missões parametrizáveis). A análise dos desvios de trajetória ainda presentes
nesses testes e as propostas para melhorar a precisão estão em
`ANALISE_DESVIOS_TRAJETORIA.md`.

Em 31/12/2026 foram implementados os itens 1 a 7 da analise de desvios
(`FECHAR_RUMO_ULTIMO_PIVO`, `IMU_KP_YAW_RETA` 4,0 + integral curto,
`FUSAO_SENSORIAL_ATIVA` 1 com realimentacao na reta, `VELOCIDADE_GIRO_RPM` 18,
trim das rodas, piso/cabos do lado 3 como acao de bancada e telemetria ESP-NOW
em unicast para o MAC do gateway). Compilacao: 1.165.504 B de flash (88%) e
124.560 B de RAM (38%); 5 suites nativas e 40 testes Python verdes (1 skip). O
robo foi gravado pela COM4 e, sem USB, o quadrado via WebSocket validou os
ajustes em 31/12/2026: `CONCLUIDO` em 22,57 s, `yawReal = 360,10 graus` (erro
+0,10 grau), derivas das retas -3,2 / -1,2 / -0,1 / -0,4 graus e inercia media
dos pivos 5,1 graus; dump com 415 `REC` + 8 `SEG` em
`robo_monitor/logs/quadrado_ws_20261231_135031/`. O item 7 (ESP-NOW unicast)
tambem foi validado no mesmo dia com o gateway na COM5 (MAC
`3C:71:BF:9D:54:68` confirmado): quadrado em 21,65 s, `yawReal = 360,26 graus`,
telemetria a 50 ms (20 Hz) em movimento e dump com 404 `REC` + 8 `SEG`
(`robo_monitor/logs/quadrado_espnow_20261231_135707/`). Pendente apenas a
revisao fisica do piso/cabos do lado 3 (item 6). O item 6 foi reavaliado em
outro local (31/12/2026): o quadrado fechou em 360,50 graus, com derivas nas
retas de -1,5 / -2,0 / -1,3 / -0,8 graus e sem anomalia no lado 3, indicando
perturbacao pontual de piso/cabo em vez de defeito do robo
(`robo_monitor/logs/quadrado_ws_20261231_1404/dump.txt`). Numa nova repeticao
(~14:08) o quadrado fechou em 361,18 graus, mas a reta 4 teve uma perturbacao
pontual (+5,7 graus, com M1 ~365 ticks atras da direita e IMU/odometria em
sinais opostos), indicando perda de aderencia/obstaculo fisico pontual e nao
defeito fixo de um lado (`robo_monitor/logs/quadrado_ws_20261231_140806/`).
Com carga adicional e em outra posicao (~14:11), o quadrado durou ~34,5 s e
fechou em 359,10 graus, com derivas nas retas de -0,1 / -2,3 / -1,2 / -2,1
graus; a inercia dos pivos caiu para 2,3-3,8 graus e os pivos 1-3 ficaram 2-3
graus aquem de 90 (recalibrar a antecipacao do pivo se a carga for permanente).
Logs em `robo_monitor/logs/quadrado_ws_20261231_141107/`. De volta sem carga
(~14:21), o quadrado fechou em 360,42 graus em ~20,7 s, com pivos 1-3 em
90,2 / 90,1 / 89,7 graus: a antecipacao de 5,7 graus segue adequada sem carga
(so reduzir para ~3-3,5 graus se a carga for permanente); o trim de M1 pode
receber ajuste fino futuro (M1 ainda ~92 ticks atras). Logs em
`robo_monitor/logs/quadrado_ws_20261231_142100/`.

Em 27/12/2026, uma investigação dos desvios nas retas e ângulos identificou e
corrigiu: (1) **feedback positivo** na correção de rumo em linha reta
(`sync_corr += yawError * IMU_KP_YAW_RETA` → `-=`); (2) retentativas e checagem
de `PMU_STATUS` no boot da BMI160 (`imu_bmi160.h`); (3) calibração de
`DIST_RODAS_MM = 111.9f` e `PIVO_ANTECIPACAO_GRAUS = 5.7f` em `config.h`; e
(4) retorno temporário à curva média da V4 (`curvaPWM_paraRPM`) em
`pid_controller.h`. No último quadrado via WebSocket (com bateria baixa,
7,10–7,20 V sob carga), a divergência caiu de `79,23°` para `18,40°` e os pivôs
ficaram em `89,00°–90,75°`. Novos testes aguardam recarga completa da bateria.

## Último teste de referência

No quadrado executado pelo dashboard em 18/12/2026:

- O robô completou os quatro lados e chegou ao estado `CONCLUIDO`.
- As distâncias estimadas pelos encoders ficaram entre 498,4 e 500,3 mm.
- O fechamento estimado pelo mapa do dashboard foi 13,6 mm.
- O rumo real final reportado foi 359,96°.
- A divergência acumulada entre IMU e odometria chegou a 19,16°.
- Foram recebidas 384 amostras durante aproximadamente 35,6 s.

As medidas de distância e fechamento são estimativas da telemetria/odometria;
não substituem medição física com régua no percurso.

## Regras de trabalho da V5

1. Implementar novas mudanças apenas em `firmware_robo2wd_v5/`.
2. Manter a V4 em `legacy/firmware_robo2wd_v4/` como referência de recuperação.
3. Atualizar este documento e o manual quando os comportamentos da V5 forem
   alterados ou novamente validados.
4. Não considerar `secrets.h` versionado: após um clone, criar esse arquivo a
   partir de `firmware_robo2wd_v5/secrets.h.example` e inserir as credenciais
   locais fora do Git.
5. **REGRA OBRIGATÓRIA — Core ESP32 fixado em `3.1.2`:** não atualizar, substituir
   ou compilar este projeto com outra versão do core `esp32:esp32` (ex.: `3.3.x`
   causa estouro de `.dram0.bss` e falhas de link). Antes de compilar ou gravar,
   garanta que `esp32:esp32@3.1.2` está instalado. Um eventual porte para versões
   mais novas do core exige um trabalho dedicado de recondicionamento e validação.

## Compilação

O sketch ativo é `firmware_robo2wd_v5/firmware_robo2wd_v5.ino`. A CI compila a
V5 e o gateway; os testes nativos e Python também apontam para o firmware V5.

## Logging por segmento e dashboard (25/12/2026)

A V5 passou a registrar, no fim de cada segmento, um resumo com ticks no corte
e após a estabilização, timestamps de início/corte/fim, yaw de corte/final,
inércia e bateria. O dump Serial/WS imprime essas linhas (`SEG`) depois das
amostras (`REC`), o logger remoto grava `<sessao>_segmentos.csv` e o `--replay`
gera `<saida>_segmentos.csv`; o CSV de amostras continua com 17 colunas, então
dumps antigos seguem válidos. O dashboard mostra "Concluído" sem o lado interno
5 (e "Interrompido" em parada/bateria/estol). Nenhum parâmetro de movimento foi
alterado.

O firmware compila (1.164.416 B de flash / 124.552 B de RAM) e os testes
nativos e Python passam. O resumo `SEG` foi validado no solo no quadrado de
30/12/2026: o dump via WebSocket trouxe 8 linhas `SEG` com `status=0`
(4 retas + 4 pivôs) depois das 413 amostras `REC`. As Etapas 1, 2 e 5 do plano
seguem pendentes de medição física; o planejamento e o protocolo estão em
`PLANO_MELHORIAS_TESTES_MOVIMENTO_V5.md`.

