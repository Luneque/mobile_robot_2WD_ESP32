# Ideias Exploratórias de Evolução (Gerado por IA)

> [!WARNING]
> **Aviso Importante:** Este documento contém **apenas sugestões exploratórias de possíveis alterações geradas por Inteligência Artificial**, com base na arquitetura observada no projeto. **Não representa um planejamento oficial, roadmap aprovado ou compromisso de implementação futura.** Este arquivo pode ou não ser consultado por outros agentes ou desenvolvedores como referência opcional.

---

Considerando o hardware atual (**ESP32-D0WD-V3**, ESCs via **MCPWM**, encoders em quadratura 4x via **PCNT**, IMU **BMI160** via I2C, **GPIO 23** livre) e o software (**FSM não-bloqueante**, **Wi-Fi/WebSocket + Dashboard**, **ESP-NOW**), há várias frentes promissoras que poderiam ser exploradas sem trocar a plataforma base:

## 1. Controle e Estimação de Estado
* **Fusão Sensorial (Filtro Complementar ou Kalman Estendido — EKF):** Hoje a odometria (`g_yawOdom`) e a IMU (`g_yawAbs`) são comparadas como diagnóstico (`diverg`). Fundir encoders + giroscópio + acelerômetro em um EKF leve (2D: $x, y, \theta$) reduz o impacto do *bias* do giroscópio em repouso e corrige escorregamentos pontuais das rodas.
  * *Análise de viabilidade (28/12/2026):* **Alta viabilidade técnica** (o ESP32-D0WD-V3 tem FPU e folga de CPU/RAM a 50 Hz). Para o quadrado atual, o ganho é moderado/baixo (`gyroBias` em `+0.002` a `+0.008 °/s`, fechamento em `359.96°`, divergência `-8°` a `-9°`). Para missões longas, começar por um **filtro complementar leve** para $\theta$ é mais simples e vantajoso que um EKF completo.
* **Perfil de Velocidade em S (S-Curve / Jerk-Limited):** Substituir a rampa trapezoidal linear por uma curva em S suaviza a aceleração e a desaceleração, diminuindo a derrapagem na partida/parada e potencialmente eliminando o resíduo angular de ~2° nos pivôs sem depender tanto de pulso de frenagem fixa.
  * *Análise de viabilidade (28/12/2026):* **Alta viabilidade técnica** (chegou a ser prototipado em M1/M2 antes de revertido em `603ff02`), mas **baixo ganho atual**: com a fiação firme, `DIST_RODAS_MM = 111.9f`, `PIVO_ANTECIPACAO_GRAUS = 5.7f` e feedforward individual, os pivôs já fecham em `89.75°–91.40°` (média `90.19°–90.83°`). Baixa prioridade; útil apenas como melhoria opcional de suavidade mecânica em velocidades maiores.
* **Controle de Trajetória Contínua (Pure Pursuit ou Stanley):** Em vez de alternar discretamente entre `RETA` e `PIVO`, o robô pode seguir *waypoints* $(x, y)$ com arcos suaves em movimento contínuo, reduzindo tempo de percurso e desgaste mecânico.
  * *Análise de viabilidade (28/12/2026):* **Viabilidade média-alta** — o hardware suporta bem, mas exige refatorar a FSM (`RETA`/`PIVO` discretos → pose contínua $(x, y, \theta)$ e *waypoints*). É a **ideia de maior valor como evolução** do item 1, abrindo caminho para curvas suaves e missões arbitrárias.

## 2. Segurança e Autonomia de Hardware
* **Monitoramento de Bateria + Compensação Dinâmica de Tensão:** Concluir o divisor de tensão pendente (`PIN_BATTERY_ADC`) e usar a tensão medida não só para corte de segurança (LiPo 2S), mas também para **compensar o feedforward de PWM** em tempo real conforme a bateria descarrega.
* **Uso do GPIO 23 Livre:** O pino livre pode receber um sensor de fim de curso/choque, sensor ultrassônico/ToF (ou interrupção `INT1` da própria BMI160 para detecção de colisão/impacto ou *Data Ready* sincronizado por hardware).

## 3. Telemetria, Operação e Simulação
* **Comandos de Trajetória Dinâmica via WebSocket/ESP-NOW:** Evoluir o protocolo atual (`start`, `Reta 500`, `Pivô 90`) para aceitar sequências arbitrárias de *waypoints* ou scripts de missão enviados diretamente pelo Dashboard ou pelo script Python.
* **Auto-Calibração em Bancada/Solo:** Criar um modo de rotina automática que execute retas e pivôs de teste, meça a inércia pós-corte e sugira (ou grave na NVS) os valores ótimos de `RETA_ANTECIPACAO_MM`, `PIVO_ANTECIPACAO_GRAUS` e `CURVA_FATOR_CARGA`.
* **Gêmeo Digital / Replay em Simulador:** Aproveitar os logs CSV já gerados pelo `robo_ws_logger.py` e os testes nativos em C++ (`tests/native/`) para rodar simulações *Hardware-in-the-Loop* (HIL) ou *Software-in-the-Loop* (SIL) testando novos ganhos de PID e perfis de rampa antes de ir para o solo.
