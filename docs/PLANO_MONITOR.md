
### Planejamento do novo monitor de telemetria para Versões 6 e posteriores do projeto.

A ideia principal neste novo dashboard é poder trabalhar com duas situações distintas:
	- Trajetórias predefinidas, expandindo o teste de quadrado já existente.
		- No mapa deve ser possível selecionar o tipo de teste em um botão split.
		- Trajetórias simples poderão ser selecionas além do quadrado atual, mantendo apenas a área limite de 50cm x 50cm.
	- Missões parametrizadas, com segmentos digitados ou lidos de arquivos (já presente).
		- A dashboard deve possuir um segundo mapa para missão parametrizada, com o usuário clicando no mapa e definindo os waypoints. 
		- Nesse mapa, o robô está no centro de um sistema de coordenadas, com x e y indo de -50cm até +50cm. 

A dashboard deve manter o campo "Telemetria" no alto da tela, mas com ajustes nos botões. É preciso ter um start para o trajeto predefinido e outro para o trajeto da missão definida pelo usuário. Só um stop é necessário. Botões para outros testes também podem ser necessários/mantidos, como reta para frente e para trás e pivô horário e anti-horário. Manter também os botões de download e dump.

Abaixo seria necessário posicionar os dois mapas: o para trajetos predefinidos (similar ao quadrado atual) e outro para o usuário clicar nos waypoints. Tomar cuidado para que a representação do robô e o rastro do movimento real apareça apenas no mapa que está em uso.

Abaixo na tela apareceriam os gráficos de telemetria e outras informações relevantes, como os dados que atualmente aparecem junto com o mapa de trajetória.

---

## Estado da implementação (01/01/2027)

Implementado em `firmware_robo2wd_v6/wifi_telemetry.h`, sem alterações de
firmware/controle. Decisões fechadas com o operador:

- **Presets** (todos partem da mesma pose: (500, 0) no mapa predefinido,
  rumo +Y, e cabem em 500×500 mm): Quadrado 500 (`missao_default`, mantém
  `FECHAR_360`), Retângulo 500×300, Triângulo equilátero 500, Losango e Ida e
  volta 500. Os presets fora do quadrado são missões arbitrárias (sem
  fechamento automático de 360°).
- **Mapa predefinido:** janela fixa de −100…600 mm (mesma do quadrado V5); o
  caminho esperado é recalculado para o preset escolhido no seletor.
- **Mapa de waypoints:** área fixa −500…+500 mm, robô no centro (0,0) rumo +Y.
  Cada clique adiciona um waypoint, compilado em pivô pelo menor arco + reta.
  Há pivô final opcional para voltar ao rumo +Y, fechar no início e limpar.
  Limite de 16 segmentos (até 8 waypoints com giro+reta); retas mínimas de
  50 mm; giros < 1° são omitidos.
- **Sincronização:** texto e waypoints descrevem a mesma missão do usuário;
  editar o texto reconstrói os waypoints e clicar no mapa regenera o texto.
  Importação apenas de `.txt` no formato `R/P` (comentários `#`/`//`).
- **Layout:** dois mapas lado a lado no desktop (empilhados no celular); o
  mapa inativo fica apagado e só o mapa em uso desenha rastro e robô. Na barra
  superior: START predefinido, START missão do usuário e um único STOP; os
  diagnósticos e download/dump continuam. Dados de diagnóstico/posição foram
  para um card próprio abaixo dos mapas e acima dos gráficos.
- **Execução:** START predefinido usa `missao_default` + `missao_run` para o
  quadrado e `missao_limpar` + `missao_add` + `missao_run` para os demais
  presets; START missão faz o mesmo com o texto/waypoints do usuário. O envio
  aguarda cada `ACK` antes do próximo comando (timeout de 2,5 s).
- **Diagnósticos:** continuam como missão temporária no firmware; o dashboard
  limpa o rastro, usa o último mapa ativo e omite o caminho esperado da missão
  enquanto o diagnóstico está em foco.
- **Rastro:** o rumo desenhado é relativo ao yaw capturado no início de cada
  execução, alinhando ideal e real sem mudar o controle. O rastro continua
  integrado com `yawReal`.

Resultado: 48 testes Python verdes (sem skips), incluindo compilação de
waypoints/presets em Node; 6 suítes nativas verdes; compilação
`esp32:esp32@3.1.2` com 1.195.208 B de flash (91%) e 124.496 B de RAM (37%).
Implantação (01/01/2027): firmware com o novo dashboard gravado na COM4 e boot
verificado (IMU OK, Wi-Fi `192.168.0.103`, HTTP/WS ativos, ESC armado, missão
padrão de 8 segmentos); dashboard novo confirmado via HTTP. O operador
executou vários testes no robô e relatou funcionamento conforme esperado;
novos testes conjuntos serão realizados no futuro.
