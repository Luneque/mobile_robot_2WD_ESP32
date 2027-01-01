/**
 * wifi_telemetry.h — Driver de telemetria Wi-Fi do robô 2WD V6
 *
 * Dependências (instalar via Arduino Library Manager):
 *   - "WebSockets" by Markus Sattler (arduinoWebSockets) — WebSocketsServer.h
 *   - "ArduinoJson" by Benoit Blanchon v7              — ArduinoJson.h
 *
 * Built-in do ESP32 Arduino core (não precisam instalar):
 *   - WiFi.h, WebServer.h, ESPmDNS.h
 *
 * Uso típico:
 *   WifiTelemetry telemetry;
 *   void setup() { telemetry.begin(); }
 *   void loop()  { telemetry.handle(); telemetry.sendTelemetry(pkt); }
 */

#ifndef WIFI_TELEMETRY_H
#define WIFI_TELEMETRY_H

// A publicacao de telemetria e o atendimento do socket ficam em uma tarefa
// dedicada. A escrita no TCP e' sincrona: quando o peer nao drena, ela
// bloqueia por ate ~1 s (timeout de retransmissao) e, como era feita dentro
// do loop de controle, congelava o controle com os motores no ultimo PWM —
// o robô saia da trajetoria. O laço apenas enfileira, sem esperar.
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

// ─────────────────────────────────────────────────────────────────────────────
// Includes
// ─────────────────────────────────────────────────────────────────────────────
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>

#include "secrets.h"   // WIFI_SSID, WIFI_PASSWORD
#include "chartjs_asset.h"   // Chart.js 4.5.1 gz (servido em /chartjs.min.js)
#include "fila_comandos.h"   // fila de comandos WS/ESP-NOW (item 9)

// ─────────────────────────────────────────────────────────────────────────────
// Configurações com valores padrão (podem ser sobreescritas via config.h)
// ─────────────────────────────────────────────────────────────────────────────
#ifndef WIFI_MDNS_NAME
#define WIFI_MDNS_NAME          "robo"   // acessível como robo.local
#endif
#ifndef WIFI_HTTP_PORT
#define WIFI_HTTP_PORT          80
#endif
#ifndef WIFI_WS_PORT
#define WIFI_WS_PORT            81
#endif
#ifndef WIFI_CONNECT_TIMEOUT_MS
#define WIFI_CONNECT_TIMEOUT_MS 10000   // 10 s de timeout na conexão
#endif
// Limite de clientes WebSocket simultaneos: cada cliente multiplica o custo
// do broadcast; excedentes sao recusados no evento de conexao.
#ifndef MAX_WS_CLIENTS
#define MAX_WS_CLIENTS          3
#endif
// Fila de linhas de dump (REC/SEG/marcadores) enviada da tarefa de rede.
// Profundidade 2: o loop enfileira uma linha por vez e tenta de novo no
// ciclo seguinte se a fila estiver cheia (nunca espera). A profundidade
// pequena e' proposital: cada linha ocupa TELEM_LINHA_MAX bytes de DRAM e
// o firmware opera com a .dram0.bss no limite.
#ifndef FILA_DUMP_MAX
#define FILA_DUMP_MAX           2
#endif
// Tamanho maximo de uma linha de dump enfileirada. Cobre o pior caso de REC
// (~141 B, ver test_recorder) e de SEG (~143 B).
#ifndef TELEM_LINHA_MAX
#define TELEM_LINHA_MAX         160
#endif

// ─────────────────────────────────────────────────────────────────────────────
// Struct de Telemetria
// ─────────────────────────────────────────────────────────────────────────────
struct TelemetryPacket {
    uint32_t    ts;          // millis() desde o boot
    const char* estado;      // "AGUARDO","RETA","PIVO","PAUSA","CONCLUIDO","EMERGENCIA","FALHA"
    int         lado;        // indice sequencial do segmento (1–16)
    int         totalLados;  // numero de segmentos da execucao (default 8)
    float       yaw;         // graus (com sinal, relativo ao início do segmento)
    float       yawAbs;      // graus (rumo global; zerado no start, usado no mapa 2D)
    float       yawOdom;     // graus (rumo por odometria dos encoders, ticks com sinal)
    float       yawFundido;  // graus (filtro complementar 1D em modo sombra)
    float       diverg;      // graus (yawAbs - yawOdom): divergencia IMU x odometria
    float       gyroBias;    // graus/s (bias residual do giroscopio, medido no boot)
    int32_t     odomSoma;    // soma de (dT1 - dT2) integrada (diagnostico)
    uint32_t    odomCiclos;  // quantos ciclos de controle integraram a odometria
    float       inercia;     // graus (giro da IMU depois do corte, na pausa)
    float       inerciaOdom; // graus (giro da odometria depois do corte)
    float       yawReal;     // graus (yawAbs + g_inerciaTotal: o rumo real)
    float       rpm1;        // RPM motor esquerdo
    float       rpm2;        // RPM motor direito
    int32_t     ticks1;      // ticks encoder esquerdo (valor absoluto)
    int32_t     ticks2;      // ticks encoder direito  (valor absoluto)
    int32_t     ticksAlvo;   // ticks alvo do segmento
    uint32_t    pwm1;        // PWM motor 1 em microsegundos
    uint32_t    pwm2;        // PWM motor 2 em microsegundos
    float       rpmAlvo;     // RPM alvo do perfil trapezoidal
    float       vbat;        // tensao da bateria (V); -1 = desabilitado
    uint8_t     vbatNivel;   // 0 ok, 1 atencao, 2 critico
    uint32_t    loopMaxMs;   // maior intervalo entre duas iteracoes do loop desde a ultima amostra
        float       secMs;       // duracao (ms) do pior bloco do loop desde a ultima amostra
        uint8_t     secId;       // id do pior bloco: 1 Wi-Fi, 2 telemetria, 3 gravador, 4 bateria, 5 controle
        // Resumo do segmento finalizado (Etapa 3). resumoTs == 0 indica "sem resumo";
        // o valor é publicado até o próximo segmento iniciar.
        uint32_t    resumoTs;
            uint32_t    resumoTsInicio;
            uint32_t    resumoTsCorte;
            uint32_t    resumoTsEst;
            uint8_t     resumoLado;
        uint8_t     resumoTipo;       // 0 = reta, 1 = pivô
        uint8_t     resumoStatus;     // 0 = concluído, 1 = interrompido
        int32_t     resumoCorte1, resumoCorte2;
        int32_t     resumoEst1, resumoEst2;
        float       resumoYawCorte;
        float       resumoYawEst;
        float       resumoInercia;
        float       resumoVbat;
    };

// ─────────────────────────────────────────────────────────────────────────────
// Dashboard HTML embutido em PROGMEM
// ─────────────────────────────────────────────────────────────────────────────
static const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1.0"/>
<title>Robô 2WD — Telemetria V6</title>
<script src="/chartjs.min.js"></script>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:#0d1117;color:#c9d1d9;font-family:'Segoe UI',sans-serif;padding:16px}
  h1{font-size:1.3rem;color:#58a6ff;margin-bottom:12px;letter-spacing:.05em}
  /* ---- Status bar / comandos ---- */
  #statusBar{display:flex;align-items:center;gap:12px;flex-wrap:wrap;margin-bottom:14px;
             background:#161b22;border-radius:8px;padding:10px 14px;border:1px solid #30363d}
  #dot{width:12px;height:12px;border-radius:50%;background:#f85149;flex-shrink:0;
       box-shadow:0 0 6px #f85149}
  #dot.on{background:#3fb950;box-shadow:0 0 8px #3fb950}
  #connTxt{font-size:.85rem;color:#8b949e}
  #badge{padding:4px 12px;border-radius:20px;font-size:.9rem;font-weight:600;
         background:#21262d;color:#8b949e;border:1px solid #30363d;transition:background .3s}
  #badge.RETA      {background:#1f4e9e;color:#a5d3ff;border-color:#388bfd}
  #badge.PIVO      {background:#5c3a00;color:#ffa657;border-color:#d29922}
  #badge.AGUARDO   {background:#21262d;color:#8b949e;border-color:#30363d}
  #badge.CONCLUIDO {background:#0f3d20;color:#3fb950;border-color:#238636}
  #badge.EMERGENCIA{background:#3d0f0f;color:#f85149;border-color:#da3633}
  #badge.FALHA     {background:#3d0f0f;color:#f85149;border-color:#da3633}
  #badge.PAUSA     {background:#2d1f00;color:#e3b341;border-color:#9e6a03}
  #segTxt{font-size:.85rem;color:#8b949e}
  .btn{padding:7px 14px;border-radius:6px;border:none;cursor:pointer;font-size:.82rem;
       font-weight:600;transition:opacity .2s;background:#21262d;color:#c9d1d9}
  .btn:hover{opacity:.85}
  .btn:disabled{opacity:.35;cursor:not-allowed}
  .btn.start{background:#238636;color:#fff}
  .btn.stop{background:#da3633;color:#fff}
  .btn.blue{background:#1f6feb;color:#fff}
  .btn.small{font-size:.72rem;padding:3px 10px}
  .sep{width:1px;align-self:stretch;background:#30363d;margin:0 2px}
  /* ---- Cards ---- */
  .card{background:#161b22;border:1px solid #30363d;border-radius:10px;padding:12px;margin-bottom:14px}
  .card h2{font-size:.8rem;color:#8b949e;margin-bottom:8px;text-transform:uppercase;letter-spacing:.06em;
           display:flex;align-items:center;gap:8px;flex-wrap:wrap}
  /* ---- Mapas lado a lado ---- */
  #maps{display:grid;grid-template-columns:repeat(2,minmax(300px,1fr));gap:14px;margin-bottom:14px}
  @media (max-width:760px){#maps{grid-template-columns:1fr}}
  .map-card{margin-bottom:0;transition:opacity .3s,border-color .3s}
  .map-card.ativo{border-color:#388bfd}
  .map-card.inativo{opacity:.45;filter:saturate(.55)}
  .map-card canvas{width:100%!important;max-width:420px;max-height:none!important;aspect-ratio:1;
                   background:#0d1117;border-radius:6px;display:block;margin:0 auto}
  #cMapUser{cursor:crosshair}
  .map-legend{display:flex;align-items:center;gap:12px;margin-top:8px;font-size:.72rem;color:#8b949e;flex-wrap:wrap}
  .map-legend i{display:inline-block;vertical-align:middle;margin-right:2px}
  .map-legend i.bl{width:14px;height:3px;border-radius:2px;background:#388bfd}
  .map-legend i.gr{width:14px;height:3px;border-radius:2px;background:#3fb950}
  .map-legend i.or{width:8px;height:8px;border-radius:50%;background:#f0883e}
  select{background:#0d1117;color:#c9d1d9;border:1px solid #30363d;border-radius:6px;
         padding:5px 8px;font-size:.78rem;text-transform:none;letter-spacing:0}
  .wp-controls{display:flex;gap:10px;flex-wrap:wrap;align-items:center;margin-top:8px;font-size:.75rem;color:#8b949e}
  .wp-controls label{display:flex;align-items:center;gap:5px;cursor:pointer}
  /* ---- Editor de missão ---- */
  #missaoTxt{width:100%;background:#0d1117;color:#c9d1d9;border:1px solid #30363d;border-radius:6px;
             padding:8px;font:13px monospace;resize:vertical}
  .editor-bar{margin-top:8px;display:flex;gap:8px;flex-wrap:wrap;align-items:center}
  .import{display:inline-block}
  #missaoStatus{font-size:.78rem;color:#8b949e}
  /* ---- Diagnóstico e posição ---- */
  #diag{font:11px 'Segoe UI',monospace;color:#8b949e;line-height:1.6}
  #posInfo{font-size:.75rem;color:#8b949e;text-transform:none;letter-spacing:0;margin-left:auto}
  /* ---- Gráficos ---- */
  #charts{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:14px;margin-top:14px}
  .card#charts .card{margin-bottom:0}
  .chart-card{margin-bottom:0}
  .zoom{margin-left:auto;display:flex;align-items:center;gap:4px;text-transform:none;letter-spacing:0}
  .zoom button{background:#21262d;color:#8b949e;border:1px solid #30363d;border-radius:4px;
               width:22px;height:20px;line-height:1;font-size:.8rem;cursor:pointer;padding:0}
  .zoom button:hover{background:#30363d;color:#c9d1d9}
  .zoom span{font-size:.68rem;color:#8b949e;min-width:96px;text-align:center}
  #charts canvas{width:100%!important;max-height:200px}
</style>
</head>
<body>
<h1>🤖 Robô 2WD — Telemetria V6</h1>

<div id="statusBar">
  <div id="dot"></div>
  <span id="connTxt">Desconectado</span>
  <span id="badge" class="AGUARDO">AGUARDO</span>
  <span id="segTxt">Segmento — de —</span>
  <button class="btn start" id="btnStartPre" onclick="iniciarPredefinido()" title="Executa o trajeto predefinido selecionado">▶ START predefinido</button>
  <button class="btn start" id="btnStartUser" onclick="iniciarMissaoUsuario()" title="Executa a missão do usuário (texto ou waypoints)">▶ START missão</button>
  <button class="btn stop" id="btnStop" onclick="sendCmd('stop')" title="Interrompe a trajetória imediatamente">■ STOP</button>
  <span class="sep"></span>
  <button class="btn" id="btnReta"  onclick="executarDiagnostico('t')" title="Uma reta de 500 mm, para no fim (diagnóstico de escala)">➡ Reta 500</button>
  <button class="btn" id="btnRetaRe" onclick="executarDiagnostico('b')" title="Uma reta de 500 mm em ré, para no fim (diagnóstico de escala)">⬅ Reta 500 ré</button>
  <button class="btn" id="btnPivo"  onclick="executarDiagnostico('g')" title="Um pivô de 90° no lugar, para no fim (diagnóstico de ângulo)">⟳ Pivô 90</button>
  <button class="btn" id="btnPivo360" onclick="executarDiagnostico('q')" title="Uma volta de 360° contínua no lugar (diagnóstico IMU × odometria)">⟳ Pivô 360</button>
  <button class="btn" id="btnPivo360Horario" onclick="executarDiagnostico('w')" title="Uma volta de 360° no sentido horário (diagnóstico IMU × odometria)">⟲ Pivô 360 horário</button>
  <span class="sep"></span>
  <button class="btn blue" id="btnCsv" onclick="downloadCsv()">⬇ Download CSV</button>
  <button class="btn" id="btnDump" onclick="sendCmd('dump')">🗄 Dump RAM</button>
</div>

<div id="maps">
  <div class="card map-card ativo" id="cardMapPre">
    <h2>Trajeto predefinido
      <select id="presetSel" onchange="selecionarPreset(this.value)"></select>
    </h2>
    <canvas id="cMapPre" width="400" height="400"></canvas>
    <div class="map-legend">
      <span><i class="bl"></i> Esperado</span>
      <span><i class="gr"></i> Rastro real</span>
      <span><i class="or"></i> Robô</span>
      <span style="margin-left:auto">Início em (500, 0), rumo +Y</span>
    </div>
  </div>

  <div class="card map-card inativo" id="cardMapUser">
    <h2>Missão do usuário — waypoints</h2>
    <canvas id="cMapUser" width="400" height="400" title="Clique para adicionar um waypoint"></canvas>
    <div class="map-legend">
      <span><i class="bl"></i> Esperado</span>
      <span><i class="gr"></i> Rastro real</span>
      <span><i class="or"></i> Robô / waypoints</span>
      <span style="margin-left:auto">Centro (0, 0), rumo +Y; área ±500 mm</span>
    </div>
    <div class="wp-controls">
      <label><input type="checkbox" id="chkPivoFinal" onchange="alternarPivoFinal()"/> Pivô final (volta ao rumo +Y)</label>
      <button class="btn small" id="btnWpFechar" onclick="fecharWaypointsNoInicio()">Fechar no início</button>
      <button class="btn small" id="btnWpLimpar" onclick="limparWaypoints()">Limpar waypoints</button>
      <button class="btn small" onclick="resetMap()" title="Recomeça o rastro na origem do mapa ativo">Reset rastro</button>
    </div>
  </div>
</div>

<div class="card" id="missaoCard">
  <h2>Missão do usuário — texto (uma linha por segmento)</h2>
  <textarea id="missaoTxt" rows="5" spellcheck="false" oninput="aoDigitarMissao()"
    placeholder="R 500&#10;P 90&#10;R -500">R 500
P 90
R 500
P 90
R 500
P 90
R 500
P 90</textarea>
  <div class="editor-bar">
    <label class="btn import" for="fileMissao">📁 Importar .txt</label>
    <input type="file" id="fileMissao" accept=".txt,text/plain" style="display:none" onchange="importarArquivoMissao(this)"/>
    <button class="btn" id="btnMissaoAplicar" onclick="carregarMissaoUsuario()">↻ Aplicar texto</button>
    <button class="btn blue" id="btnMissaoLer" onclick="lerMissao()">📋 Ler do robô</button>
    <span id="missaoStatus">R 500 / P 90 (mm / graus; use - para ré/horário). Máx. 16 segmentos; clique no mapa de waypoints para montar a missão.</span>
  </div>
</div>

<div class="card" id="diagCard">
  <h2>Diagnóstico e posição <span id="posInfo">X 0 mm | Y 0 mm | θ 0.0°</span></h2>
  <div id="diag">aguardando telemetria…</div>
</div>

<div id="charts">
  <div class="card chart-card"><h2>RPM (Esq / Dir)<span class="zoom"><button onclick="zoom('rpm',-1)" title="Menos tempo (zoom in)">−</button><span id="zoom-rpm">—</span><button onclick="zoom('rpm',1)" title="Mais tempo (zoom out)">+</button><button onclick="resetZoom('rpm')" title="Janela padrão">↺</button></span></h2><canvas id="cRpm"></canvas></div>
  <div class="card chart-card"><h2>Yaw (°)<span class="zoom"><button onclick="zoom('yaw',-1)" title="Menos tempo (zoom in)">−</button><span id="zoom-yaw">—</span><button onclick="zoom('yaw',1)" title="Mais tempo (zoom out)">+</button><button onclick="resetZoom('yaw')" title="Janela padrão">↺</button></span></h2><canvas id="cYaw"></canvas></div>
  <div class="card chart-card"><h2>PWM µs (M1 / M2)<span class="zoom"><button onclick="zoom('pwm',-1)" title="Menos tempo (zoom in)">−</button><span id="zoom-pwm">—</span><button onclick="zoom('pwm',1)" title="Mais tempo (zoom out)">+</button><button onclick="resetZoom('pwm')" title="Janela padrão">↺</button></span></h2><canvas id="cPwm"></canvas></div>
</div>

<script>
// ---- Dados históricos para CSV ----
const csvRows = [];

// ---- Janela deslizante com zoom horizontal ----
// O histórico completo mantido no cliente é maior que a janela visível, para
// que o botão "+" possa mostrar mais tempo sem depender de nova telemetria.
// A telemetria em movimento chega a ~20 Hz: 1 amostra ≈ 50 ms.
const HIST = 2400;                                  // ~120 s de histórico por gráfico
const ZOOM_STEPS = [25, 50, 75, 150, 300, 600, 1200, 2400];
const WIN_DEFAULT = 2;                              // 75 amostras ≈ 3,75 s
const winIdx = {rpm:WIN_DEFAULT, yaw:WIN_DEFAULT, pwm:WIN_DEFAULT};

// O painel recebe telemetria a 2 Hz mesmo com o robô parado (CONCLUIDO/
// AGUARDO). Empurrar essas amostras ociosas para os gráficos enchia o buffer
// de 2400 e fazia a série real sumir para a esquerda. Só RETA/PIVO alimentam
// os gráficos; numa nova execução o histórico recomeça do zero.
const ESTADOS_GRAFICO = ['RETA','PIVO'];
let ultimoEstadoGraf = null;
let tInicioExecGraf = 0;
let estadoRobo = 'AGUARDO';

// ---- Odometria / mapas 2D ----
// A pose é mantida relativa ao início da execução: (0,0) e rumo 0 = pose
// inicial da missão. Cada mapa aplica seu próprio deslocamento de origem
// (predefinido em (500,0); waypoints em (0,0)).
const MM_PER_TICK = 0.04799656; // 66mm diâmetro / 4320 ticks
let posX = 0, posY = 0;
let prevTicks = 0;
let ultAvgTicks = 0;
let trajectory = [{x: 0, y: 0}];
let curHeadingDeg = 0;      // Rumo relativo ao início da execução (0 = +Y, 90 = +X)
let rumoReal = 0;          // Rumo global REAL (graus, anti-horário = positivo), já com a inércia
let offsetRumo = null;      // yaw→rumo capturado no início da execução (referência do mapa)
let lastSt = '', lastSide = -1;
let mapaAtivo = 'pre';      // 'pre' (trajeto predefinido) ou 'user' (waypoints/texto)
let modoDiagnostico = false;

const JANELA_PRED = {minX:-100, maxX:600, minY:-100, maxY:600};
const JANELA_USER = {minX:-500, maxX:500, minY:-500, maxY:500};
const mapas = {
  pre:  {canvasId:'cMapPre',  janela:JANELA_PRED, origem:{x:500, y:0}},
  user: {canvasId:'cMapUser', janela:JANELA_USER, origem:{x:0, y:0}}
};

function normalizarRumo(a) {
  return ((a % 360) + 360) % 360;
}
function normalizarAngulo180(a) {
  let r = ((a + 180) % 360 + 360) % 360 - 180;
  return r === -180 ? 180 : r;
}

function resetMap() {
  posX = 0; posY = 0;
  prevTicks = ultAvgTicks;
  trajectory = [{x: 0, y: 0}];
  drawMap();
}
function limparRastroMapa() {
  posX = 0; posY = 0;
  trajectory = [{x: 0, y: 0}];
  prevTicks = ultAvgTicks;
  drawMap();
}

// Converte o yaw absoluto do firmware para o rumo global do mapa.
// O BMI160 tem o eixo Z para cima: yaw positivo = rotação ANTI-HORÁRIA
// (regra da mão direita). O mapa usa ângulos HORÁRIO-positivos
// (0 = +Y, 90 = +X), então o rumo é o negativo do yaw.
function yawParaRumo(graus) {
  return ((-graus) % 360 + 360) % 360;
}

function updateOdometry(d) {
  const curAvgTicks = (d.t1 + d.t2) / 2;
  ultAvgTicks = curAvgTicks;

  // Detecta transição de segmento (mudou estado ou índice)
  const estadoAnterior = lastSt;
  const ladoAnterior = lastSide;
  const mudouSeg = (d.st !== lastSt || d.sd !== lastSide);
  lastSt = d.st; lastSide = d.sd;

  const emMov = ESTADOS_GRAFICO.includes(d.st);
  const iniciouExec = emMov && (!ESTADOS_GRAFICO.includes(estadoAnterior) ||
                                (d.sd === 1 && ladoAnterior > 1));
  if (iniciouExec) {
    // Nova execução (inclusive diagnóstico): rastro recomeça e a referência
    // de rumo é recapturada no primeiro segmento.
    posX = 0; posY = 0; curHeadingDeg = 0;
    offsetRumo = null;
    trajectory = [{x: 0, y: 0}];
  }
  if (mudouSeg) prevTicks = curAvgTicks;

  // Integra o rumo global REAL (já com a inércia) a partir do yaw da IMU.
  // Na reta, o robô anda no rumo corrente; o yaw medido já inclui o desvio real.
  if (d.st === 'RETA') {
    // Usa o rumo REAL (yawAbs + inercia). O yawAbs é o valor congelado no
    // corte; sem a inércia o rastro sai torto (~5 graus por pivô a menos).
    rumoReal = (d.yawReal !== undefined) ? d.yawReal
             : (d.yawAbs !== undefined ? d.yawAbs : rumoReal);
    if (offsetRumo === null) offsetRumo = yawParaRumo(rumoReal);
    curHeadingDeg = normalizarRumo(yawParaRumo(rumoReal) - offsetRumo);

    const deltaTicks = curAvgTicks - prevTicks;
    if (deltaTicks > 0) {
      const deltaDist = deltaTicks * MM_PER_TICK;
      const rad = (curHeadingDeg * Math.PI) / 180.0;
      posX += deltaDist * Math.sin(rad);
      posY += deltaDist * Math.cos(rad);
      trajectory.push({x: posX, y: posY});
      // Limitado: sessão longa no dashboard não pode crescer sem teto.
      if (trajectory.length > 5000) trajectory.splice(0, trajectory.length - 5000);
      prevTicks = curAvgTicks;
    }
  } else if (d.st === 'PIVO') {
    // No pivô, o rumo acompanha o yaw real, relativo ao início da execução.
    rumoReal = (d.yawReal !== undefined) ? d.yawReal
             : (d.yawAbs !== undefined ? d.yawAbs : rumoReal);
    if (offsetRumo === null) offsetRumo = yawParaRumo(rumoReal);
    curHeadingDeg = normalizarRumo(yawParaRumo(rumoReal) - offsetRumo);
    prevTicks = curAvgTicks;
  }
}

// Missão padrão no cliente (mesma do firmware). O caminho ideal é gerado a
// partir da origem relativa; o mapa predefinido desenha deslocado para (500,0).
function missaoPadraoJS() {
  const seg = [];
  for (let i = 0; i < 4; i++) {
    seg.push({tipo:'r', valor:500, sentido:1, flags:0});
    seg.push({tipo:'p', valor:90, sentido:1, flags:(i === 3 ? 1 : 0)});
  }
  return {n:8, seg};
}

function segsDePares(pares) {
  const out = [];
  for (const par of pares) {
    out.push({tipo:par[0], valor:par[1], sentido:par[2] || 1, flags:0});
  }
  return out;
}

// Presets: todos partem da mesma pose (origem relativa, rumo +Y) e cabem em
// 500x500 mm. O quadrado usa o comando missao_default (com FECHAR_360); os
// demais são missões arbitrárias (sem fechamento automático de 360°).
const PRESETS = [
  {id:'quadrado', nome:'Quadrado 500', seg:missaoPadraoJS().seg},
  {id:'retangulo', nome:'Retângulo 500×300', seg:segsDePares([
    ['r',500,1],['p',90,1],['r',300,1],['p',90,1],
    ['r',500,1],['p',90,1],['r',300,1],['p',90,1]])},
  {id:'triangulo', nome:'Triângulo equilátero 500', seg:segsDePares([
    ['r',500,1],['p',120,1],['r',500,1],['p',120,1],['r',500,1],['p',120,1]])},
  {id:'losango', nome:'Losango', seg:segsDePares([
    ['r',280,1],['p',60,1],['r',280,1],['p',120,1],
    ['r',280,1],['p',60,1],['r',280,1],['p',120,1]])},
  {id:'idaVolta', nome:'Ida e volta 500', seg:segsDePares([
    ['r',500,1],['p',180,1],['r',500,1]])}
];
let presetSelecionado = 0;

function missaoPredefinidaAtual() {
  const p = PRESETS[presetSelecionado] || PRESETS[0];
  return {n:p.seg.length, seg:p.seg};
}

function gerarCaminhoIdeal(m, startX, startY, startHeading) {
  let x = startX, y = startY, h = startHeading;
  const pts = [{x, y}];
  const segs = (m && m.seg) ? m.seg : [];
  for (const s of segs) {
    if (!s || !(s.valor > 0)) continue;
    if (s.tipo === 'r') {
      const d = s.valor * (s.sentido < 0 ? -1 : 1);
      const rad = (h * Math.PI) / 180.0;
      x += d * Math.sin(rad);
      y += d * Math.cos(rad);
      pts.push({x, y});
    } else {
      // yaw positivo (anti-horário) diminui o rumo no mapa (horário-positivo)
      h -= s.sentido * s.valor;
    }
  }
  return pts;
}

function posicaoFinalMissao(segs) {
  let x = 0, y = 0, h = 0;
  for (const s of (segs || [])) {
    if (!s) continue;
    if (s.tipo === 'r') {
      const d = s.valor * (s.sentido < 0 ? -1 : 1);
      const rad = (h * Math.PI) / 180.0;
      x += d * Math.sin(rad);
      y += d * Math.cos(rad);
    } else {
      h -= s.sentido * s.valor;
    }
  }
  return {x, y, h:normalizarRumo(h)};
}

function extrairWaypointsDeSegmentos(segs) {
  let x = 0, y = 0, h = 0;
  const pts = [];
  for (const s of (segs || [])) {
    if (!s) continue;
    if (s.tipo === 'r') {
      const d = s.valor * (s.sentido < 0 ? -1 : 1);
      const rad = (h * Math.PI) / 180.0;
      x += d * Math.sin(rad);
      y += d * Math.cos(rad);
      pts.push({x, y});
    } else {
      h -= s.sentido * s.valor;
    }
  }
  return pts;
}

// Compila uma lista de waypoints (coordenadas em mm, origem no centro,
// rumo inicial +Y) em segmentos R/P do firmware. O giro usa o menor arco;
// giros < 1° são omitidos. Com pivoFinal=true acrescenta um pivô para voltar
// ao rumo inicial (+Y). Função pura para testes.
function compilarWaypoints(pontos, pivoFinal) {
  let x = 0, y = 0, h = 0;
  const seg = [];
  const lista = Array.isArray(pontos) ? pontos : [];
  for (const p of lista) {
    if (!p || !isFinite(p.x) || !isFinite(p.y)) continue;
    const dx = p.x - x, dy = p.y - y;
    const dist = Math.hypot(dx, dy);
    if (dist < 0.5) continue;
    if (dist < 50) return {ok:false, segments:[], erro:'reta menor que 50 mm'};
    if (dist > 2000) return {ok:false, segments:[], erro:'reta maior que 2000 mm'};
    const alvo = normalizarRumo(Math.atan2(dx, dy) * 180 / Math.PI);
    const delta = normalizarAngulo180(alvo - h); // >0 = horário no mapa
    let aplicouPivo = false;
    if (Math.abs(delta) >= 1) {
      const valorP = Math.round(Math.abs(delta) * 10) / 10;
      seg.push({tipo:'p', valor:valorP, sentido:(delta > 0 ? -1 : 1)});
      h = normalizarRumo(h + (delta > 0 ? valorP : -valorP));
      aplicouPivo = true;
    }
    if (!aplicouPivo) h = h; // rumo praticamente igual ao alvo
    const valorR = Math.round(dist * 10) / 10;
    seg.push({tipo:'r', valor:valorR, sentido:1});
    x += dx; y += dy;
    if (aplicouPivo) h = alvo;
  }
  if (pivoFinal && seg.length) {
    const delta = normalizarAngulo180(0 - h);
    if (Math.abs(delta) >= 1) {
      const valorP = Math.round(Math.abs(delta) * 10) / 10;
      seg.push({tipo:'p', valor:valorP, sentido:(delta > 0 ? -1 : 1)});
      h = normalizarRumo(h + (delta > 0 ? valorP : -valorP));
    }
  }
  if (!seg.length) return {ok:false, segments:[], erro:'missão vazia'};
  if (seg.length > 16) return {ok:false, segments:[], erro:'mais de 16 segmentos'};
  return {ok:true, segments:seg, erro:''};
}

function formatarNumero(v) {
  return String(Math.round(v * 100) / 100);
}
function segmentosParaTexto(segs) {
  return (segs || []).map(s => {
    const valor = (s.sentido < 0 ? -1 : 1) * s.valor;
    return (s.tipo === 'r' ? 'R' : 'P') + ' ' + formatarNumero(valor);
  }).join('\n');
}

// ---- Parser do texto de missão ----
// Parser puro do texto do editor: uma linha por segmento, no formato
// "R 500" / "P 90" / "R -500" / "P -90"; linhas vazias e comentarios (# ou //)
// sao ignorados. O sinal vira sentido (+1/-1) no comando missao_add.
function parseMissaoTexto(texto) {
  const linhas = String(texto || '').split(/\r?\n/);
  const segments = [];
  for (let i = 0; i < linhas.length; i++) {
    const linha = linhas[i].trim();
    if (!linha || linha.startsWith('#') || linha.startsWith('//')) continue;
    if (segments.length >= 16) {
      return {ok:false, segments:[], erro:'maximo de 16 segmentos na linha ' + (i + 1)};
    }
    const m = /^([RrPp])\s+([+-]?\d+(?:\.\d+)?)$/.exec(linha);
    if (!m) return {ok:false, segments:[], erro:'sintaxe invalida na linha ' + (i + 1)};
    const tipo = m[1].toLowerCase() === 'r' ? 'r' : 'p';
    const valor = parseFloat(m[2]);
    if (!isFinite(valor) || valor === 0) {
      return {ok:false, segments:[], erro:'valor invalido na linha ' + (i + 1)};
    }
    const abs = Math.abs(valor);
    if (tipo === 'r' && (abs < 50 || abs > 2000)) {
      return {ok:false, segments:[], erro:'reta fora de 50-2000 mm na linha ' + (i + 1)};
    }
    if (tipo === 'p' && (abs < 1 || abs > 360)) {
      return {ok:false, segments:[], erro:'pivo fora de 1-360 graus na linha ' + (i + 1)};
    }
    segments.push({tipo, valor:abs, sentido:(valor < 0 ? -1 : 1)});
  }
  if (!segments.length) return {ok:false, segments:[], erro:'missao vazia'};
  return {ok:true, segments, erro:''};
}

// ---- Estado da missão do usuário (texto e waypoints sincronizados) ----
let userSegments = [];
let userWaypoints = [];
let userPivoFinal = false;
let _missaoInputTimer = 0;

function setMissaoStatus(txt) {
  const el = document.getElementById('missaoStatus');
  if (el) el.textContent = txt;
}

function atualizarTextoUsuario() {
  const ta = document.getElementById('missaoTxt');
  if (ta) ta.value = segmentosParaTexto(userSegments);
}

function aplicarMissaoDoTexto(txt, origemMsg) {
  const r = parseMissaoTexto(txt);
  if (!r.ok) { setMissaoStatus('Erro: ' + r.erro); return false; }
  userSegments = r.segments;
  userWaypoints = extrairWaypointsDeSegmentos(userSegments);
  userPivoFinal = false;
  const chk = document.getElementById('chkPivoFinal');
  if (chk) chk.checked = false;
  setMissaoStatus((origemMsg || 'Missão aplicada') + ': ' + userSegments.length +
                  ' segmento(s), ' + userWaypoints.length + ' waypoint(s).');
  drawMap();
  return true;
}

function carregarMissaoUsuario() {
  const ta = document.getElementById('missaoTxt');
  aplicarMissaoDoTexto(ta ? ta.value : '', 'Texto aplicado');
}

function aoDigitarMissao() {
  if (_missaoInputTimer) clearTimeout(_missaoInputTimer);
  _missaoInputTimer = setTimeout(() => {
    _missaoInputTimer = 0;
    const ta = document.getElementById('missaoTxt');
    const r = parseMissaoTexto(ta ? ta.value : '');
    if (!r.ok) { setMissaoStatus('Erro: ' + r.erro); return; }
    userSegments = r.segments;
    userWaypoints = extrairWaypointsDeSegmentos(userSegments);
    userPivoFinal = false;
    const chk = document.getElementById('chkPivoFinal');
    if (chk) chk.checked = false;
    setMissaoStatus('Texto aplicado: ' + userSegments.length + ' segmento(s).');
    drawMap();
  }, 200);
}

function importarArquivoMissao(input) {
  const arq = input && input.files && input.files[0];
  if (!arq) return;
  const leitor = new FileReader();
  leitor.onload = () => {
    const ta = document.getElementById('missaoTxt');
    if (ta) ta.value = String(leitor.result || '');
    if (aplicarMissaoDoTexto(String(leitor.result || ''), 'Arquivo ' + arq.name)) {
      const el = document.getElementById('missaoStatus');
      if (el) el.textContent = 'Arquivo importado (' + arq.name + '): ' +
        userSegments.length + ' segmento(s).';
    }
    if (input) input.value = '';
  };
  leitor.onerror = () => setMissaoStatus('Erro ao ler o arquivo.');
  leitor.readAsText(arq, 'utf-8');
}

function adicionarWaypointUsuario(x, y) {
  if (userWaypoints.length) {
    const ult = userWaypoints[userWaypoints.length - 1];
    if (Math.hypot(ult.x - x, ult.y - y) < 0.5) {
      return {ok:false, erro:'ponto igual ao waypoint anterior'};
    }
  }
  const pontos = userWaypoints.concat([{x:x, y:y}]);
  const comp = compilarWaypoints(pontos, userPivoFinal);
  if (!comp.ok) return comp;
  userWaypoints = pontos;
  userSegments = comp.segments;
  atualizarTextoUsuario();
  return {ok:true};
}

function aoClicarMapaUsuario(ev) {
  if (executandoAgora()) {
    setMissaoStatus('Robô em movimento: aguarde terminar ou use STOP.');
    return;
  }
  setMapaAtivo('user');
  const canvas = ev.currentTarget;
  const rect = canvas.getBoundingClientRect();
  const px = (ev.clientX - rect.left) * (canvas.width / rect.width);
  const py = (ev.clientY - rect.top) * (canvas.height / rect.height);
  const p = transformarMapa(canvas, JANELA_USER).toMap(px, py);
  const x = Math.round(p.x), y = Math.round(p.y);
  if (Math.abs(x) > 500 || Math.abs(y) > 500) {
    setMissaoStatus('Waypoint fora da área (-500 a +500 mm).');
    return;
  }
  const res = adicionarWaypointUsuario(x, y);
  if (!res.ok) {
    setMissaoStatus('Waypoint rejeitado: ' + res.erro + '.');
    return;
  }
  setMissaoStatus('Waypoint ' + userWaypoints.length + ' adicionado (' + x + ', ' + y +
                  ' mm) — ' + userSegments.length + ' segmento(s).');
  drawMap();
}

function alternarPivoFinal() {
  const chk = document.getElementById('chkPivoFinal');
  const alvo = !!(chk && chk.checked);
  if (!userWaypoints.length) {
    if (chk) chk.checked = !alvo;
    setMissaoStatus('Adicione waypoints antes de ativar o pivô final.');
    return;
  }
  const comp = compilarWaypoints(userWaypoints, alvo);
  if (!comp.ok) {
    if (chk) chk.checked = !alvo;
    setMissaoStatus('Pivô final não aplicado: ' + comp.erro + '.');
    return;
  }
  userPivoFinal = alvo;
  userSegments = comp.segments;
  atualizarTextoUsuario();
  setMissaoStatus((alvo ? 'Pivô final ativado' : 'Pivô final removido') +
                  ' — ' + userSegments.length + ' segmento(s).');
  drawMap();
}

function fecharWaypointsNoInicio() {
  if (executandoAgora()) return;
  if (userWaypoints.length < 2) {
    setMissaoStatus('Adicione pelo menos 2 waypoints para fechar no início.');
    return;
  }
  const res = adicionarWaypointUsuario(0, 0);
  if (!res.ok) { setMissaoStatus('Não foi possível fechar: ' + res.erro + '.'); return; }
  setMissaoStatus('Trajeto fechado no início — ' + userSegments.length + ' segmento(s).');
  drawMap();
}

function limparWaypoints() {
  if (executandoAgora()) return;
  userWaypoints = [];
  userSegments = [];
  userPivoFinal = false;
  const chk = document.getElementById('chkPivoFinal');
  if (chk) chk.checked = false;
  const ta = document.getElementById('missaoTxt');
  if (ta) ta.value = '';
  setMissaoStatus('Missão do usuário vazia. Clique no mapa para adicionar waypoints ou digite o texto.');
  drawMap();
}

// ---- Presets e mapas ----
function inicializarPresets() {
  const sel = document.getElementById('presetSel');
  if (!sel) return;
  sel.innerHTML = '';
  PRESETS.forEach((p, i) => {
    const opt = document.createElement('option');
    opt.value = String(i);
    opt.textContent = p.nome;
    sel.appendChild(opt);
  });
  sel.value = String(presetSelecionado);
}

function selecionarPreset(valor) {
  const i = parseInt(valor, 10);
  if (!isFinite(i) || i < 0 || i >= PRESETS.length) return;
  presetSelecionado = i;
  if (!executandoAgora()) setMapaAtivo('pre');
  const p = PRESETS[presetSelecionado];
  setMissaoStatus('Trajeto predefinido: ' + p.nome + ' (' + p.seg.length + ' segmentos).');
  drawMap();
}

function setMapaAtivo(origem) {
  mapaAtivo = (origem === 'user') ? 'user' : 'pre';
  const cPre = document.getElementById('cardMapPre');
  const cUser = document.getElementById('cardMapUser');
  if (cPre) { cPre.classList.toggle('ativo', mapaAtivo === 'pre');
              cPre.classList.toggle('inativo', mapaAtivo !== 'pre'); }
  if (cUser) { cUser.classList.toggle('ativo', mapaAtivo === 'user');
               cUser.classList.toggle('inativo', mapaAtivo !== 'user'); }
}

function transformarMapa(canvas, janela) {
  const w = canvas.width, h = canvas.height;
  const margin = 40;
  const viewW = Math.max(janela.maxX - janela.minX, 1);
  const viewH = Math.max(janela.maxY - janela.minY, 1);
  const scale = Math.min((w - 2 * margin) / viewW, (h - 2 * margin) / viewH);
  const cx = (janela.minX + janela.maxX) / 2;
  const cy = (janela.minY + janela.maxY) / 2;
  return {
    scale: scale,
    toScreen: (x, y) => ({x: w / 2 + (x - cx) * scale, y: h / 2 - (y - cy) * scale}),
    toMap: (px, py) => ({x: cx + (px - w / 2) / scale, y: cy - (py - h / 2) / scale})
  };
}

function desenharMapa(tipo) {
  const cfg = mapas[tipo];
  const canvas = document.getElementById(cfg.canvasId);
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const w = canvas.width, h = canvas.height;
  const tr = transformarMapa(canvas, cfg.janela);
  const j = cfg.janela;
  const ativo = (mapaAtivo === tipo);
  const ox = cfg.origem.x, oy = cfg.origem.y;

  ctx.clearRect(0, 0, w, h);
  ctx.save();

  // Grade de fundo (100 mm por quadrícula)
  ctx.strokeStyle = '#21262d';
  ctx.lineWidth = 1;
  const gx0 = Math.ceil(j.minX / 100) * 100, gx1 = Math.floor(j.maxX / 100) * 100;
  const gy0 = Math.ceil(j.minY / 100) * 100, gy1 = Math.floor(j.maxY / 100) * 100;
  for (let gx = gx0; gx <= gx1; gx += 100) {
    const p1 = tr.toScreen(gx, j.minY), p2 = tr.toScreen(gx, j.maxY);
    ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
  }
  for (let gy = gy0; gy <= gy1; gy += 100) {
    const p1 = tr.toScreen(j.minX, gy), p2 = tr.toScreen(j.maxX, gy);
    ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
  }
  if (tipo === 'user') {
    // Eixos X=0 e Y=0 do sistema centrado
    ctx.strokeStyle = '#30363d';
    ctx.lineWidth = 1.5;
    let p1 = tr.toScreen(0, j.minY), p2 = tr.toScreen(0, j.maxY);
    ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
    p1 = tr.toScreen(j.minX, 0); p2 = tr.toScreen(j.maxX, 0);
    ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
  }

  // 1. Caminho esperado (azul tracejado). Em diagnóstico no mapa ativo ele
  // não corresponde ao movimento temporário, então é omitido.
  const missaoDesenho = (tipo === 'pre')
    ? missaoPredefinidaAtual()
    : {n:userSegments.length, seg:userSegments};
  const idealRel = gerarCaminhoIdeal(missaoDesenho, 0, 0, 0);
  const ideal = idealRel.map(p => ({x:p.x + ox, y:p.y + oy}));
  const mostrarIdeal = !(ativo && modoDiagnostico);
  if (mostrarIdeal && ideal.length > 1) {
    ctx.strokeStyle = '#388bfd';
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    const sp0 = tr.toScreen(ideal[0].x, ideal[0].y);
    ctx.moveTo(sp0.x, sp0.y);
    for (let i = 1; i < ideal.length; i++) {
      const sp = tr.toScreen(ideal[i].x, ideal[i].y);
      ctx.lineTo(sp.x, sp.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);

    if (tipo === 'pre') {
      // Rótulos de vértices do trajeto predefinido
      ctx.fillStyle = '#58a6ff';
      ctx.font = '10px "Segoe UI", sans-serif';
      const pInicio = tr.toScreen(ideal[0].x, ideal[0].y);
      ctx.fillText('Início (' + ideal[0].x.toFixed(0) + ',' + ideal[0].y.toFixed(0) + ')',
                   pInicio.x - 30, pInicio.y + 16);
      const nRot = Math.min(ideal.length - 1, 8);
      for (let i = 1; i < nRot; i++) {
        const pi = tr.toScreen(ideal[i].x, ideal[i].y);
        const ultimo = (i === ideal.length - 1);
        if (ultimo && Math.hypot(ideal[i].x - ideal[0].x, ideal[i].y - ideal[0].y) < 0.01) continue;
        ctx.fillText('P' + i + ' (' + ideal[i].x.toFixed(0) + ',' + ideal[i].y.toFixed(0) + ')',
                     pi.x - 15, pi.y - 8);
      }
    }
  }

  // Waypoints definidos pelo usuário (sempre visíveis no mapa de waypoints)
  if (tipo === 'user') {
    ctx.font = '10px "Segoe UI", sans-serif';
    for (let i = 0; i < userWaypoints.length; i++) {
      const wp = userWaypoints[i];
      const sp = tr.toScreen(wp.x, wp.y);
      ctx.fillStyle = '#f0883e';
      ctx.beginPath(); ctx.arc(sp.x, sp.y, 3.5, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#ffa657';
      ctx.fillText(String(i + 1), sp.x + 6, sp.y - 5);
    }
  }

  // 2. Rastro real e robô aparecem SOMENTE no mapa em uso.
  if (ativo) {
    if (trajectory.length > 1) {
      ctx.strokeStyle = '#3fb950';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      const sp0 = tr.toScreen(trajectory[0].x + ox, trajectory[0].y + oy);
      ctx.moveTo(sp0.x, sp0.y);
      for (let i = 1; i < trajectory.length; i++) {
        const sp = tr.toScreen(trajectory[i].x + ox, trajectory[i].y + oy);
        ctx.lineTo(sp.x, sp.y);
      }
      ctx.stroke();
    }

    const curPos = tr.toScreen(posX + ox, posY + oy);
    ctx.fillStyle = '#f0883e';
    ctx.beginPath(); ctx.arc(curPos.x, curPos.y, 6, 0, Math.PI * 2); ctx.fill();

    const headingRad = (curHeadingDeg * Math.PI) / 180.0;
    const arrowLen = 18;
    const arrowX = curPos.x + arrowLen * Math.sin(headingRad);
    const arrowY = curPos.y - arrowLen * Math.cos(headingRad);
    ctx.strokeStyle = '#ffa657';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(curPos.x, curPos.y);
    ctx.lineTo(arrowX, arrowY);
    ctx.stroke();

    ctx.fillStyle = '#c9d1d9';
    ctx.font = '11px "Segoe UI", monospace';
    ctx.fillText('X: ' + posX.toFixed(0) + ' mm | Y: ' + posY.toFixed(0) + ' mm', 10, 20);
    ctx.fillText('θ: ' + normalizarRumo(curHeadingDeg).toFixed(1) + '°', 10, 36);
  }
  ctx.restore();
}

function atualizarPosInfo() {
  const el = document.getElementById('posInfo');
  if (!el) return;
  el.textContent = 'X ' + posX.toFixed(0) + ' mm | Y ' + posY.toFixed(0) +
                   ' mm | θ ' + normalizarRumo(curHeadingDeg).toFixed(1) + '°';
}

function drawMap() {
  desenharMapa('pre');
  desenharMapa('user');
  atualizarPosInfo();
}

// ---- Gráficos ----
function mkDs(label, color, dash){
  return {label, data:[], borderColor:color, backgroundColor:'transparent',
          borderWidth:1.5, pointRadius:0, borderDash:dash||[]};
}
function mkChart(id, ds, yLabel){
  return new Chart(document.getElementById(id),{
    type:'line',
    data:{labels:[], datasets:ds},
    options:{animation:false, responsive:true, maintainAspectRatio:false,
      plugins:{legend:{labels:{color:'#8b949e',boxWidth:12,font:{size:11}}}},
      scales:{
        x:{display:false},
        y:{ticks:{color:'#8b949e',font:{size:10}},grid:{color:'#21262d'},
           title:{display:!!yLabel,text:yLabel,color:'#8b949e',font:{size:10}}}
      }}
  });
}

const charts = {
  rpm: mkChart('cRpm',[mkDs('Esq','#58a6ff'), mkDs('Dir','#f78166')]),
  yaw: mkChart('cYaw',[mkDs('Yaw','#3fb950')]),
  pwm: mkChart('cPwm',[mkDs('M1','#d2a8ff'), mkDs('M2','#ffa657')])
};

// Um histórico por gráfico, independente da janela visível. Assim o zoom
// horizontal só troca o slice mostrado — não perde amostras antigas.
const hist = {};
for (const k in charts) {
  hist[k] = {labels:[], sets: charts[k].data.datasets.map(()=>[])};
}

function zoomLabel(k){
  const n = ZOOM_STEPS[winIdx[k]];
  const el = document.getElementById('zoom-'+k);
  if (el) el.textContent = n + ' amostras × ' + (n/20).toFixed(1) + ' s';
}

function redraw(k){
  const c = charts[k], h = hist[k];
  const n = ZOOM_STEPS[winIdx[k]];
  const ini = Math.max(0, h.labels.length - n);
  c.data.labels = h.labels.slice(ini);
  c.data.datasets.forEach((ds,i)=>{ ds.data = h.sets[i].slice(ini); });
  zoomLabel(k);
  c.update('none');
}

// dir < 0 = menos tempo (zoom in); dir > 0 = mais tempo (zoom out)
function zoom(k, dir){
  const ni = Math.min(ZOOM_STEPS.length - 1, Math.max(0, winIdx[k] + dir));
  if (ni !== winIdx[k]) { winIdx[k] = ni; redraw(k); }
}
function resetZoom(k){
  if (winIdx[k] !== WIN_DEFAULT) { winIdx[k] = WIN_DEFAULT; redraw(k); }
}
for (const k in charts) zoomLabel(k);

function pushPoint(k, label, ...vals){
  const h = hist[k];
  h.labels.push(label);
  vals.forEach((v,i)=>h.sets[i].push(v));
  if (h.labels.length > HIST) {
    h.labels.shift();
    h.sets.forEach(s=>s.shift());
  }
  redraw(k);
}

// ---- WebSocket e sequência de comandos com ACK ----
let ws;
let wsRetryTimer = 0;
let lastTelemetryAt = 0;
let _seq = null;
const ACK_TIMEOUT_MS = 2500;

function executandoAgora() {
  return ESTADOS_GRAFICO.includes(estadoRobo);
}

function atualizarBotoesExecucao() {
  const mov = executandoAgora();
  ['btnStartPre','btnStartUser','btnReta','btnRetaRe','btnPivo','btnPivo360',
   'btnPivo360Horario'].forEach(id => {
    const el = document.getElementById(id);
    if (el) el.disabled = mov;
  });
  const sel = document.getElementById('presetSel');
  if (sel) sel.disabled = mov;
}

function connect(){
  if (ws && (ws.readyState === WebSocket.CONNECTING || ws.readyState === WebSocket.OPEN)) return;
  const scheme = location.protocol === 'https:' ? 'wss://' : 'ws://';
  ws = new WebSocket(scheme + location.hostname + ':81/');
  ws.onopen  = ()=>{ setConn(true); };
  ws.onclose = ()=>{ setConn(false); scheduleReconnect(); };
  ws.onerror = ()=>{ setConn(false); };
  ws.onmessage = e=>{
    const raw = e.data;
    if (typeof raw === 'string' && raw.startsWith('ACK:')) { handleAck(raw); return; }
    try{ handle(JSON.parse(raw)); }catch(_){}
  };
}
function scheduleReconnect(){
  if (wsRetryTimer) return;
  wsRetryTimer = setTimeout(()=>{ wsRetryTimer = 0; connect(); },3000);
}
function setConn(on){
  document.getElementById('dot').className     = on?'on':'';
  const age = lastTelemetryAt ? Math.floor((Date.now()-lastTelemetryAt)/1000) : null;
  document.getElementById('connTxt').textContent = on
    ? (age === null ? 'WebSocket conectado — aguardando telemetria' : 'Telemetria há '+age+' s')
    : 'WebSocket desconectado — reconectando';
}
setInterval(()=>{ if (ws && ws.readyState===WebSocket.OPEN) setConn(true); },1000);
function sendCmd(cmd){
  if(ws && ws.readyState===WebSocket.OPEN) ws.send(cmd);
  else alert('Dashboard sem conexão WebSocket. Verifique o Wi-Fi e recarregue a página.');
}

function enviarProximoSeq() {
  const s = _seq;
  if (!s) return;
  if (s.idx >= s.cmds.length) {
    _seq = null;
    setMissaoStatus(s.rotulo + ': concluído.');
    return;
  }
  const cmd = s.cmds[s.idx];
  if (!(ws && ws.readyState === WebSocket.OPEN)) {
    _seq = null;
    setMissaoStatus('Conexão WebSocket perdida durante o envio.');
    return;
  }
  ws.send(cmd);
  if (s.timer) clearTimeout(s.timer);
  s.timer = setTimeout(() => {
    if (_seq === s) {
      const nome = cmd.split(' ')[0];
      _seq = null;
      setMissaoStatus('Tempo esgotado aguardando ACK de ' + nome + '.');
    }
  }, ACK_TIMEOUT_MS);
}

function enviarSequencia(cmds, rotulo) {
  if (_seq) {
    setMissaoStatus('Aguarde o envio atual terminar.');
    return false;
  }
  if (!(ws && ws.readyState === WebSocket.OPEN)) {
    setMissaoStatus('Sem conexão WebSocket.');
    return false;
  }
  _seq = {cmds: cmds.slice(), idx: 0, rotulo: rotulo, timer: 0};
  setMissaoStatus(rotulo + ': enviando ' + _seq.cmds.length + ' comando(s)...');
  enviarProximoSeq();
  return true;
}

function handleAck(raw) {
  const p = raw.split(':');
  const nome = p[1] || 'comando';
  const ok = (p[2] === 'ok');
  if (_seq) {
    const esperado = _seq.cmds[_seq.idx].split(' ')[0];
    if (nome === esperado) {
      if (_seq.timer) clearTimeout(_seq.timer);
      if (ok) {
        _seq.idx++;
        enviarProximoSeq();
      } else {
        const s = _seq;
        _seq = null;
        setMissaoStatus('ERRO em ' + nome + ': ' + (p[3] || 'rejeitado') +
                        ' (comando ' + (s.idx + 1) + '/' + s.cmds.length + ').');
      }
      return;
    }
  }
  if (ok) setMissaoStatus('OK: ' + nome);
  else setMissaoStatus('ERRO em ' + nome + ': ' + (p[3] || 'rejeitado'));
}

function comandosDaMissao(segs) {
  const cmds = ['missao_limpar'];
  for (const s of (segs || [])) {
    cmds.push('missao_add ' + s.tipo + ' ' + formatarNumero(s.valor) + ' ' +
              (s.sentido < 0 ? -1 : 1));
  }
  cmds.push('missao_run');
  return cmds;
}

function iniciarPredefinido() {
  if (executandoAgora() || _seq) {
    setMissaoStatus('Aguarde a execução/envio atual terminar.');
    return;
  }
  const p = PRESETS[presetSelecionado] || PRESETS[0];
  setMapaAtivo('pre');
  modoDiagnostico = false;
  limparRastroMapa();
  const cmds = (p.id === 'quadrado')
    ? ['missao_default', 'missao_run']
    : comandosDaMissao(p.seg);
  enviarSequencia(cmds, 'Predefinido: ' + p.nome);
  drawMap();
}

function iniciarMissaoUsuario() {
  if (executandoAgora() || _seq) {
    setMissaoStatus('Aguarde a execução/envio atual terminar.');
    return;
  }
  const ta = document.getElementById('missaoTxt');
  const r = parseMissaoTexto(ta ? ta.value : '');
  if (!r.ok) {
    setMissaoStatus('Erro: ' + r.erro);
    return;
  }
  userSegments = r.segments;
  userWaypoints = extrairWaypointsDeSegmentos(userSegments);
  setMapaAtivo('user');
  modoDiagnostico = false;
  limparRastroMapa();
  enviarSequencia(comandosDaMissao(userSegments), 'Missão do usuário');
  drawMap();
}

function executarDiagnostico(cmd) {
  if (executandoAgora() || _seq) {
    setMissaoStatus('Aguarde a execução/envio atual terminar.');
    return;
  }
  modoDiagnostico = true;
  limparRastroMapa();
  drawMap();
  if (cmd === 't') sendCmd('t');
  else if (cmd === 'b') sendCmd('b');
  else if (cmd === 'g') sendCmd('g');
  else if (cmd === 'q') sendCmd('q');
  else if (cmd === 'w') sendCmd('w');
}

// Badge colorido por estado
const STATE_CLS = ['RETA','PIVO','AGUARDO','CONCLUIDO','EMERGENCIA','FALHA','PAUSA'];
// Rótulo do segmento. CONCLUIDO/EMERGENCIA/FALHA não podem exibir o lado
// interno (que chega a 5) contra o total de 4.
function rotularSegmento(st, sd, of) {
  if (st === 'CONCLUIDO') return 'Concluído';
  if (st === 'EMERGENCIA' || st === 'FALHA') return 'Interrompido';
  return 'Segmento ' + sd + ' de ' + of;
}

let _missaoRecebida = {ativa:{n:0, pags:0, seg:[]}, rascunho:{n:0, pags:0, seg:[]}};
let _missaoInfo = {ativa:false, rascunho:false};
function lerMissao() {
  _missaoRecebida = {ativa:{n:0, pags:0, seg:[]}, rascunho:{n:0, pags:0, seg:[]}};
  _missaoInfo = {ativa:false, rascunho:false};
  setMissaoStatus('Lendo missões do robô...');
  sendCmd('missao_get');
}

function handleMissao(d) {
  const alvo = (d.alvo === 'rascunho') ? 'rascunho' : 'ativa';
  const slot = _missaoRecebida[alvo];
  if (d.pag === 0) { slot.n = d.n || 0; slot.pags = d.pags || 1; slot.seg = []; }
  const arr = Array.isArray(d.seg) ? d.seg : [];
  for (let i = 0; i < arr.length; i++) {
    const p = String(arr[i]).split(',');
    slot.seg[(d.pag || 0) * 3 + i] = {
      tipo: p[0] === 'r' ? 'r' : 'p',
      valor: parseFloat(p[1]) || 0,
      sentido: parseInt(p[2], 10) || 1,
      flags: parseInt(p[3], 10) || 0
    };
  }
  if ((d.pag || 0) >= (d.pags || 1) - 1) _missaoInfo[alvo] = true;
  if (_missaoInfo.ativa && _missaoInfo.rascunho) {
    setMissaoStatus('Robô: ativa ' + _missaoRecebida.ativa.n + ' segmento(s), rascunho ' +
                    _missaoRecebida.rascunho.n + ' segmento(s).');
  }
}

function handle(d){
  if (d && d.m === 'missao') { handleMissao(d); return; }
  lastTelemetryAt = Date.now();
  setConn(true);
  estadoRobo = d.st || 'AGUARDO';
  atualizarBotoesExecucao();
  // Atualizar badge
  const badge = document.getElementById('badge');
  badge.textContent = d.st;
  badge.className   = STATE_CLS.includes(d.st) ? d.st : 'AGUARDO';
  // Atualizar segmento
  document.getElementById('segTxt').textContent = rotularSegmento(d.st, d.sd, d.of);
  // Gráficos: só amostras de movimento. O robô publica telemetria a 2 Hz
  // quando está parado; empurrar essas amostras ociosas fazia a série sumir
  // para a esquerda. Numa nova execução, limpa o histórico e zera o tempo.
  if (ESTADOS_GRAFICO.includes(d.st)) {
    if (!ESTADOS_GRAFICO.includes(ultimoEstadoGraf)) {
      for (const k in charts) {
        hist[k].labels.length = 0;
        hist[k].sets.forEach(s => { s.length = 0; });
      }
      tInicioExecGraf = d.ts;
      for (const k in charts) redraw(k);
    }
    const t = ((d.ts - tInicioExecGraf)/1000).toFixed(1)+'s';
    pushPoint('rpm', t, d.r1, d.r2);
    pushPoint('yaw', t, d.yaw);
    pushPoint('pwm', t, d.w1, d.w2);
  }
  ultimoEstadoGraf = d.st;
  // Atualiza odometria e os dois mapas (rastro/robô só no mapa ativo)
  updateOdometry(d);
  drawMap();
  // Diagnóstico: confere o rumo da IMU contra o da odometria e o bias do giroscópio
  atualizarDiag(d);
  // CSV buffer (limitado: uma sessão longa no dashboard não pode crescer sem teto)
  const inerciaOdom = (d.inerciaOdom!==undefined) ? d.inerciaOdom : 0;
  const yawOdomFinal = d.yawOdom + inerciaOdom;
  const divergFinal = d.yawReal - yawOdomFinal;
  csvRows.push([d.ts,d.st,d.sd,d.of,d.yaw,d.yawAbs,d.yawOdom,inerciaOdom,yawOdomFinal,
                d.diverg,divergFinal,d.gyroBias,d.yawReal,d.inercia,
                d.r1,d.r2,d.t1,d.t2,d.tg,d.w1,d.w2,d.rt]);
  if (csvRows.length > 20000) csvRows.splice(0, csvRows.length - 20000);
}

// Painel de diagnóstico: divergência IMU x odometria + bias de calibragem.
// Se o giroscópio estiver errado, |diverg| cresce; se o boot foi contaminado,
// gyroBias aparece alto.
function atualizarDiag(d){
  const el = document.getElementById('diag');
  if(!el) return;
  const div = (d.diverg!==undefined) ? d.diverg : (d.yawAbs - d.yawOdom);
  const odm = (d.yawOdom!==undefined) ? d.yawOdom : NaN;
  const bias = (d.gyroBias!==undefined) ? d.gyroBias : NaN;
  const ine = (d.inercia!==undefined) ? d.inercia : 0;
  const real = (d.yawReal!==undefined) ? d.yawReal : (d.yawAbs + ine);
  const ineOdm = (d.inerciaOdom!==undefined) ? d.inerciaOdom : 0;
  const odmFinal = odm + ineOdm;
  const divReal = real - odmFinal;
  // Limiar alto de propósito: a odometria subestima ~5 graus por pivô (escala
  // de distância), então a divergência ACUMULADA passa de 5 graus mesmo com a
  // IMU saudável. O alerta é para divergências grandes demais.
  const okDiv = Math.abs(div) < 30.0;
  const okBias = Math.abs(bias) < 0.5;
  const cor = (okDiv && okBias) ? '#3fb950' : (okDiv ? '#d29922' : '#f85149');
  // Bateria: -1 = monitor desabilitado (sem divisor).
  const vbat = (d.vbat !== undefined) ? d.vbat : -1;
  const nivel = (d.vbatNivel !== undefined) ? d.vbatNivel : 0;
  const corVbat = (vbat < 0) ? '#8b949e' : (nivel >= 2 ? '#f85149' : (nivel === 1 ? '#d29922' : '#3fb950'));
  el.innerHTML =
    'rumo corte <b style="color:#58a6ff">' + ((d.yawAbs||0).toFixed(1)) + '°</b> · ' +
    'inércia <b style="color:#f38021">' + (ine>=0?'+':'') + ine.toFixed(1) + '°</b> · ' +
    'rumo real <b style="color:#3fb950">' + (real>=0?'+':'') + real.toFixed(1) + '°</b> · ' +
    'rumo odom corte <b style="color:#a371f7">' + (isNaN(odm)?'—':odm.toFixed(1)) + '°</b> · ' +
    'rumo odom final <b style="color:#a371f7">' + (isNaN(odmFinal)?'—':odmFinal.toFixed(1)) + '°</b> · ' +
    'dif. no corte <b style="color:' + cor + '">' + (isNaN(div)?'—':(div>=0?'+':'') + div.toFixed(1)) + '°</b>' +
    ' · dif. real−odom <b style="color:#3fb950">' + (isNaN(divReal)?'—':(divReal>=0?'+':'') + divReal.toFixed(1)) + '°</b>' +
    (okDiv ? '' : ' ⚠') +
    ' &nbsp;|&nbsp; bias giro <b style="color:' + (okBias?'#3fb950':'#f85149') + '">' +
    (isNaN(bias)?'—':(bias>=0?'+':'') + bias.toFixed(2)) + ' °/s</b>' +
    (okBias ? '' : ' ⚠ boot contaminado?') +
    ' &nbsp;|&nbsp; bateria <b style="color:' + corVbat + '">' +
    (vbat < 0 ? '—' : vbat.toFixed(2) + ' V') + '</b>' +
    (nivel >= 2 ? ' ⚠ CRÍTICO' : (nivel === 1 ? ' ⚠' : ''));
}

// Download CSV
let _urlCsvAnterior = null;   // revoga o blob anterior para nao vazar memoria
function downloadCsv(){
  if(!csvRows.length){ alert('Sem dados ainda.'); return; }
  const hdr = 'ts,estado,lado,totalLados,yaw,yawAbs,yawOdom,inerciaOdom,yawOdomFinal,diverg,divergFinal,gyroBias,yawReal,inercia,rpm1,rpm2,ticks1,ticks2,ticksAlvo,pwm1,pwm2,rpmAlvo\n';
  const body = csvRows.map(r=>r.join(',')).join('\n');
  const blob = new Blob([hdr+body],{type:'text/csv'});
  if (_urlCsvAnterior) URL.revokeObjectURL(_urlCsvAnterior);
  _urlCsvAnterior = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = _urlCsvAnterior;
  a.download = 'telemetria_'+Date.now()+'.csv';
  a.click();
}

// ---- Inicialização ----
function inicializarDashboard() {
  inicializarPresets();
  const ta = document.getElementById('missaoTxt');
  const r = parseMissaoTexto(ta ? ta.value : '');
  userSegments = r.ok ? r.segments : [];
  userWaypoints = extrairWaypointsDeSegmentos(userSegments);
  const cUser = document.getElementById('cMapUser');
  if (cUser) cUser.addEventListener('click', aoClicarMapaUsuario);
  setMapaAtivo('pre');
  atualizarBotoesExecucao();
  drawMap();
  connect();
}
inicializarDashboard();
</script>
</body>
</html>

)rawliteral";

// ─────────────────────────────────────────────────────────────────────────────
// Classe WifiTelemetry
// ─────────────────────────────────────────────────────────────────────────────
class WifiTelemetry {
public:
    // -------------------------------------------------------------------------
    // begin() — conecta WiFi, inicia mDNS, servidor HTTP e WebSocket
    // Retorna true se tudo ok, false se WiFi não conectou (não trava o setup)
    // -------------------------------------------------------------------------
    bool begin() {
        Serial.print(F("[WiFi] Conectando a '"));
        Serial.print(WIFI_SSID);
        Serial.print(F("' "));

        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

        // Tarefa de rede criada ANTES de esperar o Wi-Fi: filas e mutex devem
        // existir mesmo que a conexao com o AP falhe, para o dump e o ESP-NOW
        // continuarem funcionando (a tarefa so atende WS/HTTP depois de
        // _servidoresAtivos = true).
        _mutexRede = xSemaphoreCreateMutex();
        _filaTelem = xQueueCreate(8, sizeof(TelemetryPacket));
        _filaDump = xQueueCreate(FILA_DUMP_MAX, sizeof(LinhaDump));
        xTaskCreatePinnedToCore(taskTelem, "telem", 4096, this, 1, NULL, 0);

        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED) {
            if (millis() - t0 > WIFI_CONNECT_TIMEOUT_MS) {
                Serial.println(F("\n[WiFi] Timeout! Continuando sem Wi-Fi."));
                return false;  // tolerante a falha — não trava
            }
            delay(250);
            Serial.print('.');
        }

        Serial.print(F("\n[WiFi] Conectado! IP: "));
        Serial.println(WiFi.localIP());

        // mDNS — acessível como robo.local
        if (MDNS.begin(WIFI_MDNS_NAME)) {
            Serial.print(F("[mDNS] Hostname: "));
            Serial.print(WIFI_MDNS_NAME);
            Serial.println(F(".local"));
        } else {
            Serial.println(F("[mDNS] Falha ao iniciar mDNS."));
        }

        // Registra handler HTTP para "/"
        _http.on("/", [this]() {
            _http.send_P(200, "text/html", DASHBOARD_HTML);
        });
        // Chart.js servido localmente (gzip). O dashboard nao depende de CDN.
        _http.on("/chartjs.min.js", [this]() {
            _http.sendHeader("Content-Encoding", "gzip");
            _http.send_P(200, "application/javascript",
                         (PGM_P)CHARTJS_GZ, CHARTJS_GZ_LEN);
        });
        _http.begin();
        Serial.print(F("[HTTP] Servidor na porta "));
        Serial.println(WIFI_HTTP_PORT);

        // Inicia WebSocket na porta 8080
        _ws.begin();
        _ws.onEvent([this](uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
            _onWsEvent(num, type, payload, length);
        });
        Serial.print(F("[WS] WebSocket na porta "));
        Serial.println(WIFI_WS_PORT);

        _servidoresAtivos = true;
        return true;
    }

    // -------------------------------------------------------------------------
    // handle() — atende eventos WS e requisições HTTP. Chamar da tarefa de rede.
    // -------------------------------------------------------------------------
    void handle() {
        if (!_servidoresAtivos || _mutexRede == NULL) return;
        if (xSemaphoreTake(_mutexRede, pdMS_TO_TICKS(50)) != pdTRUE) return;
        _ws.loop();
        _http.handleClient();
        xSemaphoreGive(_mutexRede);
    }

    // -------------------------------------------------------------------------
    // agendarTelemetria() — enfileira um pacote para a tarefa de rede.
    // Nunca espera: se a fila estiver cheia, a amostra e' descartada. Assim o
    // laço de controle nao pode ser bloqueado pela rede.
    // -------------------------------------------------------------------------
    void agendarTelemetria(const TelemetryPacket& pkt) {
        if (_filaTelem == NULL) return;
        if (xQueueSend(_filaTelem, &pkt, 0) != pdTRUE) {
            _telemDescartadas++;   // fila cheia: rede lenta, amostra perdida
            return;
        }
        UBaseType_t esperando = uxQueueMessagesWaiting(_filaTelem);
        if (esperando > _filaTelemMax) _filaTelemMax = (uint8_t)esperando;
    }

    // Gancho para a telemetria ESP-NOW (implementada no .ino, que conhece os
    // globals de enlace). Executado pela tarefa de rede; o laço não envia nada.
    typedef void (*HookEspNow)();
    void setHookEspNow(HookEspNow fn) { _hookEspNow = fn; }

    // Gancho para linhas de dump enviadas por ESP-NOW (executado pela tarefa
    // de rede, nunca pelo laço). O destino e' o gateway (espnow.sendTelemetry).
    typedef void (*HookDumpEspNow)(const char* linha);
    void setHookDumpEspNow(HookDumpEspNow fn) { _hookDumpEspNow = fn; }

    // Fila de comandos compartilhada com o ESP-NOW (definida no .ino).
    void setFilaComandos(FilaComandos* f) { _filaCmd = f; }

    // -------------------------------------------------------------------------
    // Dump remoto: o laço so formata e enfileira; a tarefa de rede transmite.
    // enfileirarDumpLinha() nunca espera: devolve false se a fila estiver cheia
    // (o chamador tenta de novo no ciclo seguinte).
    // -------------------------------------------------------------------------
    bool enfileirarDumpLinha(const char* linha, uint8_t canal, bool bloqueia = true) {
        if (!linha || _filaDump == NULL) return false;
        LinhaDump item;
        item.canal = canal;
        strncpy(item.texto, linha, TELEM_LINHA_MAX - 1);
        item.texto[TELEM_LINHA_MAX - 1] = '\0';
        if (xQueueSend(_filaDump, &item, 0) != pdTRUE) {
            // Fila cheia (rede lenta): o chamador NAO avanca o indice e tenta
            // a mesma linha no ciclo seguinte. Conta a recusa como diagnostico.
            _dumpRecusas++;
            return false;
        }
        // Respostas de comando nao bloqueiam start/run/dump (bloqueia=false).
        if (bloqueia) {
            portENTER_CRITICAL(&_muxDump);
            _dumpPendentes++;
            portEXIT_CRITICAL(&_muxDump);
        }
        return true;
    }

    // Ha linhas de dump enfileiradas ou ainda em transmissao?
    bool dumpPendente() {
        portENTER_CRITICAL(&_muxDump);
        bool p = _dumpPendentes > 0;
        portEXIT_CRITICAL(&_muxDump);
        return p;
    }

    // Contadores de diagnostico (item 9) — publicados no Serial a cada 60 s.
    uint32_t telemetriaDescartadas() const { return _telemDescartadas; }
    uint32_t jsonTruncados() const { return _jsonTruncados; }
    uint32_t dumpRecusas() const { return _dumpRecusas; }
    uint8_t  filaTelemMax() const { return _filaTelemMax; }
    uint32_t stackMinPalavras() const { return _stackMinPalavras; }

    // -------------------------------------------------------------------------
    // sendTelemetry() — serializa TelemetryPacket em JSON e transmite via WS
    // -------------------------------------------------------------------------
    void sendTelemetry(const TelemetryPacket& pkt) {
        if (_mutexRede == NULL || !hasClients()) return;
        // Chamado apenas pela tarefa de rede; aqui bloquear nao tem problema.
        if (xSemaphoreTake(_mutexRede, portMAX_DELAY) != pdTRUE) return;

        // Chaves curtas para economizar banda
        JsonDocument doc;
        doc["ts"]  = pkt.ts;
        doc["st"]  = pkt.estado;
        doc["sd"]  = pkt.lado;
        doc["of"]  = pkt.totalLados;
        doc["yaw"] = roundf(pkt.yaw * 100.0f) / 100.0f;
        doc["yawAbs"] = roundf(pkt.yawAbs * 100.0f) / 100.0f;
        doc["yawOdom"] = roundf(pkt.yawOdom * 100.0f) / 100.0f;
        doc["yawFundido"] = roundf(pkt.yawFundido * 100.0f) / 100.0f;
        doc["diverg"] = roundf(pkt.diverg * 100.0f) / 100.0f;
        doc["gyroBias"] = roundf(pkt.gyroBias * 1000.0f) / 1000.0f;
        doc["odomSoma"] = pkt.odomSoma;
        doc["odomCiclos"] = pkt.odomCiclos;
        doc["inercia"] = roundf(pkt.inercia * 100.0f) / 100.0f;
        doc["inerciaOdom"] = roundf(pkt.inerciaOdom * 100.0f) / 100.0f;
        doc["yawReal"] = roundf(pkt.yawReal * 100.0f) / 100.0f;
        doc["r1"]  = roundf(pkt.rpm1 * 10.0f) / 10.0f;
        doc["r2"]  = roundf(pkt.rpm2 * 10.0f) / 10.0f;
        doc["t1"]  = pkt.ticks1;
        doc["t2"]  = pkt.ticks2;
        doc["tg"]  = pkt.ticksAlvo;
        doc["w1"]  = pkt.pwm1;
        doc["w2"]  = pkt.pwm2;
        doc["rt"]  = roundf(pkt.rpmAlvo * 10.0f) / 10.0f;
        doc["vbat"] = roundf(pkt.vbat * 100.0f) / 100.0f;
        doc["vbatNivel"] = pkt.vbatNivel;
        doc["lm"] = pkt.loopMaxMs;
                doc["sr"] = roundf(pkt.secMs * 10.0f) / 10.0f;   // pior bloco (ms)
                doc["si"] = pkt.secId;                            // id do pior bloco
        // Resumo do segmento (Etapa 3): publicado apos o fim e limpo no
        // inicio do proximo segmento (resumoTs == 0). A chave "rt" continua
        // sendo o RPM alvo; o tipo do segmento usa "rtype" para nao sobrescrever.
        if (pkt.resumoTs != 0) {
            doc["rs"] = pkt.resumoTs;
            doc["rti"] = pkt.resumoTsInicio;
            doc["rtc"] = pkt.resumoTsCorte;
            doc["rte"] = pkt.resumoTsEst;
            doc["rl"] = pkt.resumoLado;
            doc["rtype"] = pkt.resumoTipo;
            doc["rc1"] = pkt.resumoCorte1;
            doc["rc2"] = pkt.resumoCorte2;
            doc["re1"] = pkt.resumoEst1;
            doc["re2"] = pkt.resumoEst2;
            doc["ryc"] = roundf(pkt.resumoYawCorte * 100.0f) / 100.0f;
            doc["rye"] = roundf(pkt.resumoYawEst * 100.0f) / 100.0f;
            doc["ri"] = roundf(pkt.resumoInercia * 100.0f) / 100.0f;
            doc["rv"] = roundf(pkt.resumoVbat * 100.0f) / 100.0f;
            doc["rst"] = pkt.resumoStatus;
        }

        // Arduino Core 3.1.x (String::operator=(const char*)) chama strlen()
        // sem tratar nullptr. O Writer de String do ArduinoJson começa com
        // str = nullptr, causando LoadProhibited ao serializar a primeira
        // amostra. Buffer fixo evita essa incompatibilidade e limita o uso de
        // heap na tarefa de rede.
        char json[512];
        const size_t jsonLen = serializeJson(doc, json, sizeof(json));
        if (jsonLen > 0 && jsonLen < sizeof(json)) {
            _ws.broadcastTXT((uint8_t*)json, jsonLen);
        } else {
            _jsonTruncados++;   // pacote descartado (nao cabe nos 512 B)
        }
        xSemaphoreGive(_mutexRede);
    }

    // -------------------------------------------------------------------------
    // isConnected() — WiFi conectado?
    // -------------------------------------------------------------------------
    bool isConnected() const {
        return WiFi.status() == WL_CONNECTED;
    }

    // -------------------------------------------------------------------------
    // hasClients() — tem pelo menos um cliente WebSocket conectado?
    // -------------------------------------------------------------------------
    bool hasClients() const {
        return _clientCount > 0;
    }

    // -------------------------------------------------------------------------
    // getIP() — IP do robô na rede
    // -------------------------------------------------------------------------
    String getIP() const {
        return WiFi.localIP().toString();
    }

private:
    // -------------------------------------------------------------------------
    // Tarefa de rede — publica telemetria e atende o socket fora do laço.
    // Roda no core 0 (o loop do Arduino fica no core 1) com prioridade minima,
    // para nao competir com o controle.
    // -------------------------------------------------------------------------
    static void taskTelem(void* arg) {
        ((WifiTelemetry*)arg)->tarefaTelem();
    }

    void tarefaTelem() {
        TelemetryPacket pkt;
        for (;;) {
            // Com dump pendente nao espera: drena a fila de dump primeiro.
            TickType_t espera = dumpPendente() ? 0 : pdMS_TO_TICKS(20);
            if (xQueueReceive(_filaTelem, &pkt, espera) == pdTRUE) {
                sendTelemetry(pkt);
            }
            drenarDump();
            handle();
            if (_hookEspNow) _hookEspNow();
            // Pico de pilha desta tarefa (em palavras de 32 bits).
            uint32_t hw = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
            if (hw < _stackMinPalavras) _stackMinPalavras = hw;
            relatorioPeriodico();
        }
    }

    // Envia as linhas de dump enfileiradas pelo laco. Unico ponto que chama
    // broadcastTXT para texto puro e o hook ESP-NOW de dump: a tarefa de rede
    // e' a dona exclusiva do WebSocket.
    void drenarDump() {
        LinhaDump item;
        while (_filaDump && xQueueReceive(_filaDump, &item, 0) == pdTRUE) {
            if (item.canal == CANAL_ESPNOW) {
                if (_hookDumpEspNow) _hookDumpEspNow(item.texto);
            } else {
                enviarTextoWs(item.texto);
            }
            portENTER_CRITICAL(&_muxDump);
            if (_dumpPendentes > 0) _dumpPendentes--;
            portEXIT_CRITICAL(&_muxDump);
        }
    }

    // Texto puro via WebSocket. Chamado apenas pela tarefa de rede.
    void enviarTextoWs(const char* texto) {
        if (_mutexRede == NULL || !texto) return;
        if (xSemaphoreTake(_mutexRede, portMAX_DELAY) != pdTRUE) return;
        if (_clientCount > 0) _ws.broadcastTXT(texto);
        xSemaphoreGive(_mutexRede);
    }

    // Relatorio periodico de saude da rede (60 s): descartes, truncamentos,
    // pico da fila e pico de pilha da tarefa.
    void relatorioPeriodico() {
        uint32_t agora = millis();
        if (_relatorioInicio == 0) { _relatorioInicio = agora; return; }
        if (agora - _relatorioInicio < 60000) return;
        _relatorioInicio = agora;
        Serial.printf("[NET] telem descartadas=%lu | json truncados=%lu | dump recusas=%lu | fila telem max=%u | clientes=%u | ws recusados=%lu | stack min=%lu palavras\n",
                      (unsigned long)_telemDescartadas, (unsigned long)_jsonTruncados,
                      (unsigned long)_dumpRecusas, (unsigned)_filaTelemMax,
                      (unsigned)_clientCount, (unsigned long)_clientesRecusados,
                      (unsigned long)_stackMinPalavras);
    }

    // Item da fila de dump: linha + canal de origem (WS ou ESP-NOW).
    struct LinhaDump {
        char    texto[TELEM_LINHA_MAX];
        uint8_t canal;
    };

    WebServer         _http{WIFI_HTTP_PORT};
    WebSocketsServer  _ws{WIFI_WS_PORT};

    SemaphoreHandle_t _mutexRede = NULL;   // serializa o acesso a _ws/_http
    QueueHandle_t     _filaTelem = NULL;   // pacotes a publicar
    QueueHandle_t     _filaDump = NULL;    // linhas de dump a transmitir
    HookEspNow        _hookEspNow = NULL;  // envio ESP-NOW (implementado no .ino)
    HookDumpEspNow    _hookDumpEspNow = NULL;
    FilaComandos*     _filaCmd = NULL;     // fila de comandos compartilhada
    volatile bool     _servidoresAtivos = false;  // _ws/_http iniciados?
    volatile uint16_t _dumpPendentes = 0;  // linhas enfileiradas ainda nao transmitidas
    portMUX_TYPE      _muxDump = portMUX_INITIALIZER_UNLOCKED;
    volatile uint8_t  _clientCount = 0;    // número de clientes WS ativos
    uint32_t          _clientesMask = 0;   // bit num = cliente aceito
    volatile uint32_t _clientesRecusados = 0;

    // Contadores de diagnostico (item 9)
    volatile uint32_t _telemDescartadas = 0;
    volatile uint32_t _jsonTruncados = 0;
    volatile uint32_t _dumpRecusas = 0;
    volatile uint8_t  _filaTelemMax = 0;
    volatile uint32_t _stackMinPalavras = 0xFFFFFFFFu;
    uint32_t          _relatorioInicio = 0;

    // -------------------------------------------------------------------------
    // _onWsEvent() — callback interno de eventos WebSocket
    // -------------------------------------------------------------------------
    void _onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
        switch (type) {
            case WStype_CONNECTED: {
                // Limite de clientes: cada cliente multiplica o custo do
                // broadcast e o tempo da tarefa de rede. Excedentes sao
                // desconectados e nao entram na contagem.
                bool aceito = (num < 32) &&
                              ((_clientesMask & (1u << num)) == 0) &&
                              (_clientCount < MAX_WS_CLIENTS);
                if (aceito) {
                    _clientesMask |= (1u << num);
                    _clientCount++;
                    Serial.print(F("[WS] Cliente conectado #"));
                    Serial.println(num);
                } else {
                    _clientesRecusados++;
                    Serial.print(F("[WS] Cliente recusado (limite "));
                    Serial.print(MAX_WS_CLIENTS);
                    Serial.print(F(") #"));
                    Serial.println(num);
                    _ws.disconnect(num);
                }
                break;
            }

            case WStype_DISCONNECTED:
                if (num < 32 && (_clientesMask & (1u << num))) {
                    _clientesMask &= ~(1u << num);
                    if (_clientCount > 0) _clientCount--;
                    Serial.print(F("[WS] Cliente desconectado #"));
                    Serial.println(num);
                }
                break;

            case WStype_TEXT: {
                // Copia para buffer local terminado em NUL; o parser de
                // comandos e' o mesmo do ESP-NOW (fila_comandos.h).
                char msg[160];
                size_t n = (length < sizeof(msg) - 1) ? length : sizeof(msg) - 1;
                memcpy(msg, payload, n);
                msg[n] = '\0';

                Serial.print(F("[WS] Comando recebido: "));
                Serial.println(msg);

                ComandoRemoto cmd;
                if (comandoDeTexto(msg, CANAL_WS, cmd)) {
                    if (_filaCmd) {
                        _filaCmd->registrar(cmd);
                    } else {
                        Serial.println(F("[WS] Fila de comandos nao configurada."));
                    }
                } else {
                    Serial.println(F("[WS] Comando desconhecido (ignorado)."));
                }
                break;
            }

            default:
                break;
        }
    }
};

#endif // WIFI_TELEMETRY_H
