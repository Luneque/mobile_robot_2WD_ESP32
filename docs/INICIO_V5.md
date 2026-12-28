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

O firmware compila (1.162.564 B de flash / 124.576 B de RAM) e os testes
nativos e Python passam, mas **o resumo ainda não foi validado no solo**:
é preciso gravar o firmware, colocar o robô no solo e rodar uma reta/pivô
isolado para conferir os CSVs. As Etapas 1, 2 e 5 do plano seguem pendentes de
medição física; o planejamento e o protocolo estão em
`PLANO_MELHORIAS_TESTES_MOVIMENTO_V5.md`.

