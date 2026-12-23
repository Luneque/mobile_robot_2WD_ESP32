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

## Compilação

O sketch ativo é `firmware_robo2wd_v5/firmware_robo2wd_v5.ino`. A CI compila a
V5 e o gateway; os testes nativos e Python também apontam para o firmware V5.
