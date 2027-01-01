#include <Arduino.h>
#include "config.h"
#include "motor_control_mcpwm.h"
#include "encoder_reader_pcnt.h"
#include "pid_controller.h"
#include "robo_matematica.h"
#include "imu_bmi160.h"
#include "esp_task_wdt.h"
#include "wifi_telemetry.h"
#include "telemetry_recorder.h"
#include "espnow_link.h"
#include "fila_comandos.h"
#include "missao.h"
#include "battery_monitor.h"
#include "secrets.h"

// =========================================================================
// FIRMWARE ROBO 2WD - VERSAO 6 (missoes parametrizaveis)
// Continuação da V5 homologada (preservada em legacy/firmware_robo2wd_v5).
//  7. Wi-Fi Station Mode com dashboard WebSocket em tempo real (robo.local).
//  8. Comandos de início/parada recebidos via WebSocket (sem cabo serial).
//  9. Telemetria JSON adaptativa (20 Hz em movimento, 2 Hz parado), publicada
//     por tarefa dedicada fora do laço: RPM, Yaw, ticks, PWM, estado da FSM.
// 10. Preparado para ESP-NOW (gateway ESP32 como fallback sem Wi-Fi).
// =========================================================================

MotorControlMCPWM motors;
EncoderReaderPCNT encoders;
IMU_BMI160 imu;

PIDController pid1(PID_KP_M1, PID_KI_M1, PID_KD_M1, ESC_MIN_US, ESC_MAX_US,
                   ESC_NEUTRO_US, CURVA_RPM_M1);
PIDController pid2(PID_KP_M2, PID_KI_M2, PID_KD_M2, ESC_MIN_US, ESC_MAX_US,
                   ESC_NEUTRO_US, CURVA_RPM_M2);

WifiTelemetry wirelessTelem;
bool g_wifiOk = false;
uint32_t g_ultimaTentativaWifi = 0;   // controle da reconexao automatica
uint32_t g_lastTelemTime = 0;

// Enlace ESP-NOW com o gateway ESP32 (redundancia/alternativa ao Wi-Fi)
EspNowLink espnow;
bool g_espnowOk = false;
uint32_t g_lastEspnowTelem = 0;

// Fila unica de comandos remotos (WebSocket e ESP-NOW). Preenchida pelos
// callbacks; consumida somente pelo loop(). STOP tem flag dedicada.
FilaComandos filaComandos;

// Missoes: rascunho (editavel), ativa (ultima validada) e execucao (copia
// usada pela FSM; diagnosticos usam uma execucao temporaria de 1 segmento).
Missao g_missaoAtiva;
Missao g_missaoRascunho;
bool   g_execDiagnostico = false;  // execucao temporaria de 1 segmento
MissaoSeg g_diagSeg;
uint8_t g_segAtual = 1;

// Gravador de telemetria em RAM (para testes sem cabo serial, ex.: robô no solo)
TelemetryRecorder recorder;

// Monitor de bateria LiPo 2S (divisor R1=100k/R2=47k no GPIO 34)
BatteryMonitor battery;
float g_vbat = -1.0f;          // tensao da bateria (V); -1 = desabilitado/sem leitura
uint8_t g_vbatNivel = 0;       // 0 ok, 1 atencao, 2 critico
uint32_t g_vbatUltimoAviso = 0;
// RPM alvo INSTANTANEO do perfil trapezoidal (publicado na telemetria). Ate
// 23/11/2026 a telemetria enviava sempre o valor fixo de cruzeiro/giro.
float g_rpmAlvo = 0.0f;

// Dump incremental via WebSocket / ESP-NOW (robô sem cabo).
// O loop apenas FORMATA e ENFILEIRA uma linha por vez; quem transmite e' a
// tarefa de rede (wifi_telemetry.h), dona exclusiva do WebSocket e do
// ESP-NOW. A fila tem profundidade pequena: se estiver cheia, o loop tenta a
// MESMA linha no ciclo seguinte, sem esperar e sem perder amostras.
static bool     _dumpParaWs = false;
static bool     _dumpParaEspNow = false;
static uint16_t _dumpIdx = 0;
static uint16_t _dumpTotal = 0;
static uint16_t _dumpResumoTotal = 0;
static uint8_t  _dumpFase = 0;       // 0 amostras, 1 resumos, 2 marcador final
static uint16_t _dumpAux = 0;        // posicao dentro da fase 1
static uint32_t _dumpUltimoEnvio = 0;
static bool     _dumpTruncadoAvisado = false;
#define DUMP_WS_INTERVAL_MS 50
#define DUMP_WS_POR_LOTE    10
// Intervalo por linha: mesma taxa de antes (10 linhas a cada 50 ms), mas em
// fluxo continuo para nao encher a fila de uma vez.
#define DUMP_WS_INTERVALO_LINHA_MS (DUMP_WS_INTERVAL_MS / DUMP_WS_POR_LOTE)
// ESP-NOW: intervalo maior (rajadas descartam pacotes no gateway)
#define DUMP_ESPNOW_INTERVAL_MS 100

// Detecta linha de dump truncada: dumpSample() devolve um valor >= do tamanho
// do buffer quando o snprintf nao coube. Avisa uma unica vez por dump.
static void avisarTruncamentoDump(size_t len) {
    if (len >= DUMP_LINE_MAX && !_dumpTruncadoAvisado) {
        _dumpTruncadoAvisado = true;
        Serial.println(F("[REC] AVISO: linha de dump truncada (buffer menor que a linha)."));
    }
}

// Ha dump remoto ativo ou linhas ainda na fila da tarefa de rede?
// Enquanto verdadeiro, comandos que reiniciam a trajetoria (e limpam o
// gravador) sao recusados, para nao corromper o despejo em andamento.
static bool _infoMissaoPendente = false;

static bool dumpOcupado() {
    return _dumpParaWs || _dumpParaEspNow || wirelessTelem.dumpPendente() ||
           _infoMissaoPendente;
}

// Avanca o dump remoto um passo, sem bloquear: formata no maximo uma linha e
// tenta enfileira-la. Se a fila estiver cheia, mantem o indice para tentar de
// novo no proximo ciclo. O envio efetivo e' feito pela tarefa de rede.
static void processarDumpRemoto(uint32_t now) {
    if (!_dumpParaWs && !_dumpParaEspNow) return;

    const bool viaEspNow = _dumpParaEspNow;
    const uint32_t intervalo = viaEspNow ? DUMP_ESPNOW_INTERVAL_MS
                                         : DUMP_WS_INTERVALO_LINHA_MS;
    if (now - _dumpUltimoEnvio < intervalo) return;

    const uint8_t canal = viaEspNow ? CANAL_ESPNOW : CANAL_WS;
    bool enfileirou = false;
    // Buffer local na pilha do loop: evita mais 160 B estaticos na DRAM (o
    // firmware opera no limite da .dram0.bss). Formata uma linha por ciclo.
    char linhaDump[DUMP_LINE_MAX];

    if (_dumpFase == 0) {
        if (_dumpIdx < _dumpTotal) {
            avisarTruncamentoDump(
                recorder.dumpSample(_dumpIdx, linhaDump, sizeof(linhaDump)));
            enfileirou = wirelessTelem.enfileirarDumpLinha(linhaDump, canal);
            if (enfileirou) _dumpIdx++;
        } else if (_dumpResumoTotal > 0) {
            _dumpFase = 1;
            _dumpAux = 0;
            return;   // proxima linha sai no intervalo seguinte
        } else {
            _dumpFase = 2;
            return;
        }
    } else if (_dumpFase == 1) {
        if (_dumpAux >= (uint16_t)(2 + _dumpResumoTotal)) {
            _dumpFase = 2;
            return;
        }
        const char* linha = nullptr;
        if (_dumpAux == 0) {
            linha = "[SEG] Resumos de segmento (Etapa 3)";
        } else if (_dumpAux == 1) {
            linha = REC_SEG_CSV_HEADER;
        } else {
            size_t k = recorder.dumpResumoLinha(
                (uint16_t)(_dumpAux - 2), linhaDump, sizeof(linhaDump));
            if (k > 0) linha = linhaDump;
        }
        // Se a linha nao pode ser formatada (indice fora), apenas avanca.
        enfileirou = (linha == nullptr) ||
                     wirelessTelem.enfileirarDumpLinha(linha, canal);
        if (enfileirou) _dumpAux++;
    } else {
        enfileirou = wirelessTelem.enfileirarDumpLinha("[REC] Dump concluido.", canal);
        if (enfileirou) {
            _dumpParaWs = false;
            _dumpParaEspNow = false;
            Serial.println(F("[REC] Dump remoto enfileirado para envio."));
        }
    }

    if (enfileirou) _dumpUltimoEnvio = now;
}

// ─────────────────────────────────────────────────────────────────────────────
// Respostas de comando (ACKs e missao_get paginado)
//
// Saem pela mesma fila de texto do dump (drenada pela tarefa de rede), mas
// nao contam como dump pendente para nao bloquear comandos. Cada pagina do
// JSON cabe no payload ESP-NOW (250 B) e no buffer WS (160 B).
// ─────────────────────────────────────────────────────────────────────────────
static bool     _respPendente = false;
static uint8_t  _respCanal = CANAL_WS;
static char     _respTexto[40];   // ACK curto; paginas JSON vao direto p/ fila
static uint32_t _respUltimoEnvio = 0;

static uint8_t _infoAlvo = 0;   // 0 = ativa, 1 = rascunho
static uint8_t _infoPag = 0;
static uint8_t _infoCanal = CANAL_WS;

static uint8_t paginasMissao(const Missao& m) {
    if (m.n == 0) return 1;
    return (uint8_t)((m.n + 2) / 3);
}

static bool formatarPaginaMissao(const Missao& m, uint8_t alvo, uint8_t pag,
                                 char* out, size_t outLen) {
    if (!out || outLen < 2) return false;
    const uint8_t pags = paginasMissao(m);
    if (pag >= pags) return false;
    const uint8_t ini = (uint8_t)(pag * 3);
    uint8_t fim = (uint8_t)(ini + 3);
    if (fim > m.n) fim = m.n;

    int k = snprintf(out, outLen,
        "{\"m\":\"missao\",\"alvo\":\"%s\",\"pag\":%u,\"pags\":%u,\"n\":%u,\"seg\":[",
        alvo == 0 ? "ativa" : "rascunho", (unsigned)pag, (unsigned)pags,
        (unsigned)m.n);
    if (k < 0 || (size_t)k >= outLen) return false;
    size_t pos = (size_t)k;
    for (uint8_t i = ini; i < fim; i++) {
        const MissaoSeg& s = m.seg[i];
        int w = snprintf(out + pos, outLen - pos, "%s\"%c,%.1f,%d,%u\"",
                         (i > ini) ? "," : "",
                         (s.tipo == MISSAO_TIPO_RETA) ? 'r' : 'p',
                         s.valor, (int)s.sentido, (unsigned)s.flags);
        if (w < 0 || (size_t)w >= outLen - pos) return false;
        pos += (size_t)w;
    }
    int w = snprintf(out + pos, outLen - pos, "]}");
    if (w < 0 || (size_t)w >= outLen - pos) return false;
    return true;
}

static void enfileirarResposta(const char* texto, uint8_t canal) {
    if (!texto || !texto[0]) return;
    if (wirelessTelem.enfileirarDumpLinha(texto, canal, false)) return;
    // Fila cheia: guarda uma unica resposta pendente para o proximo ciclo.
    strncpy(_respTexto, texto, sizeof(_respTexto) - 1);
    _respTexto[sizeof(_respTexto) - 1] = '\0';
    _respCanal = canal;
    _respPendente = true;
}

static void responderComando(const char* cmd, bool ok, const char* motivo,
                             uint8_t canal) {
    char linha[96];
    if (ok) {
        snprintf(linha, sizeof(linha), "ACK:%s:ok", cmd);
    } else {
        snprintf(linha, sizeof(linha), "ACK:%s:erro:%s", cmd,
                 (motivo && motivo[0]) ? motivo : "invalido");
    }
    enfileirarResposta(linha, canal);
}

static void processarRespostas(uint32_t now) {
    if (_infoMissaoPendente) {
        const uint32_t intervalo = (_infoCanal == CANAL_ESPNOW)
            ? DUMP_ESPNOW_INTERVAL_MS : DUMP_WS_INTERVALO_LINHA_MS;
        if (_respUltimoEnvio == 0 || now - _respUltimoEnvio >= intervalo) {
            const Missao& m = (_infoAlvo == 0) ? g_missaoAtiva : g_missaoRascunho;
            const uint8_t pags = paginasMissao(m);
            if (_infoPag >= pags) {
                if (_infoAlvo == 0) {
                    _infoAlvo = 1;
                    _infoPag = 0;
                } else {
                    _infoMissaoPendente = false;
                }
            } else {
                char linha[TELEM_LINHA_MAX];
                if (formatarPaginaMissao(m, _infoAlvo, _infoPag, linha, sizeof(linha)) &&
                    wirelessTelem.enfileirarDumpLinha(linha, _infoCanal, false)) {
                    _infoPag++;
                    _respUltimoEnvio = now;
                    if (_infoPag >= pags) {
                        if (_infoAlvo == 0) {
                            _infoAlvo = 1;
                            _infoPag = 0;
                        } else {
                            _infoMissaoPendente = false;
                        }
                    }
                }
            }
        }
        return;
    }
    if (_respPendente) {
        if (_respUltimoEnvio == 0 || now - _respUltimoEnvio >= 5) {
            if (wirelessTelem.enfileirarDumpLinha(_respTexto, _respCanal, false)) {
                _respPendente = false;
                _respUltimoEnvio = now;
            }
        }
    }
}

// Cessao usada pelo despejo do gravador: alimenta o Task Watchdog e cede o
// processador. Sem isso um dump completo (~13 s) reiniciaria o robo.
static void cederEAlimentarWdt() {
    esp_task_wdt_reset();
}

uint32_t g_lastPwm1 = ESC_NEUTRO_US;
uint32_t g_lastPwm2 = ESC_NEUTRO_US;

enum EstadoSistema {
    ESTADO_FALHA_HARDWARE,
    ESTADO_ARMANDO_ESC,
    ESTADO_AGUARDO_INICIO,
    ESTADO_EXECUTANDO_TRAJETORIA,
    ESTADO_CONCLUIDO,
    ESTADO_EMERGENCIA
};

EstadoSistema estadoAtual = ESTADO_ARMANDO_ESC;

// Estrutura de controle de movimento não-bloqueante
enum SubEstadoMovimento {
    SUB_INICIAR_SEGMENTO,
    SUB_EM_MOVIMENTO,
    SUB_FRENAGEM,             // pulso de ré curto para frear antes do neutro
    SUB_PAUSA_ESTABILIZACAO
};

SubEstadoMovimento subEstado = SUB_INICIAR_SEGMENTO;

bool g_emLinhaReta = true; // true = reta, false = pivo

uint32_t g_lastLoopTime = 0;
uint32_t g_desbalStartTime = 0;

// Diagnostico de travamento do laco: maior intervalo entre duas iteracoes
// consecutivas de loop(). Publicado como "lm" na telemetria e zerado a cada
// amostra. Um valor alto significa que o controle ficou congelado por aquele
// periodo com os motores no ultimo PWM aplicado.
uint32_t g_loopAnteriorMs = 0;
uint32_t g_loopMaxMs = 0;
uint32_t g_pausaStartTime = 0;
uint32_t g_frenagemStartTime = 0;   // inicio do pulso de frenagem ativa

// Diagnostico de secao lenta: maior duracao de um bloco do loop() desde a
// ultima amostra de telemetria, e qual bloco foi (id). Publicado como "sr"
// (ms) e "si" (id). So' com isto e' possivel localizar a origem de um "lm"
// alta sem adivinhar: Wi-Fi=1, telemetria (fila)=2, gravador=3,
// bateria=4, controle/FSM=5.
uint32_t g_secMaxUs = 0;
uint8_t  g_secId    = 0;

static inline void marcarSecao(uint8_t id, uint32_t t0) {
    uint32_t d = (uint32_t)(micros() - t0);
    if (d > g_secMaxUs) { g_secMaxUs = d; g_secId = id; }
}

int32_t g_targetTicks = 0;
float g_anguloTotalGraus = 0.0f;
// Sentido do giro. Convencao de sinal do BMI160 (eixo Z para cima): yaw
// POSITIVO = rotacao ANTI-HORARIA. O mapa do dashboard renderiza -yaw.
int g_sentidoGiro = 1; // +1 = anti-horario (yaw positivo)
float g_yawStartSeg = 0.0f; // Ângulo de yaw exato no instante em que o movimento inicia
float g_yawIntegralReta = 0.0f; // integral curta do erro de rumo na reta (graus*s)
float g_yawStartGlobal = 0.0f;  // rumo global no inicio da reta (para erro via fusao)
float g_yawAbs = 0.0f;      // Rumo GLOBAL (graus, anti-horario = positivo) acumulado entre segmentos
float g_yawPrevAmostra = 0.0f; // Yaw relativo da amostra anterior (para integrar o delta)
// Rumo global por ODOMETRIA (ticks com sinal): fonte independente da IMU, usada para
// detectar divergencia entre o giroscopio e os encoders.
float g_yawOdom = 0.0f;
// Rumo fundido em modo sombra (filtro complementar 1D adaptativo).
// Quando FUSAO_SENSORIAL_ATIVA == 1 em config.h, passa a ser a referencia global.
float g_yawFundido = 0.0f;

static inline float yawGlobalAtivo() {
    return FUSAO_SENSORIAL_ATIVA ? g_yawFundido : g_yawAbs;
}
int32_t g_odomLastT1 = 0, g_odomLastT2 = 0;
// Instrumentacao de diagnostico: total de ciclos e soma de (dT1 - dT2) integrados.
uint32_t g_odomCiclos = 0;
int32_t  g_odomSoma = 0;
// Inercia: o giro que o robo ainda faz DEPOIS do corte (medido na pausa).
// Fica fora do rumo global de proposito — a IMU deriva quando os motores
// param, e somar isso ao rumo global corromperia o mapa e a telemetria.
float g_inerciaImu = 0.0f;
float g_inerciaOdom = 0.0f;
// Soma de TODAS as inercias (a do segmento atual e as anteriores). E' o que
// permite o "rumo real" global: yawReal = g_yawAbs + g_inerciaTotal.
float g_inerciaTotal = 0.0f;
// Autoteste de calibragem do giroscopio (feito no boot, com o robô parado)
float g_gyroBiasDps = 0.0f;
float g_gyroPeakDps = 0.0f;
// Os diagnosticos reta/pivo usam uma missao temporaria de 1 segmento na
// copia de execucao, sem alterar a missao ativa nem o rascunho.
int g_sentidoReta = 1;

static inline uint8_t missaoExecucaoN() {
    if (g_execDiagnostico) return 1;
    return (g_missaoAtiva.n > 0) ? g_missaoAtiva.n : 1;
}

static inline MissaoSeg missaoExecucaoSeg(uint8_t idx1) {
    if (g_execDiagnostico) return g_diagSeg;
    return g_missaoAtiva.seg[idx1 - 1];
}

static inline uint8_t totalSegmentosExecucao() {
    return missaoExecucaoN();
}


// =========================================================================
// PERFIL TRAPEZOIDAL DE VELOCIDADE
// Calcula o RPM alvo em funcao do progresso para evitar patinagem / derrapagem
// =========================================================================
float calcularRPMTrapezoidalReta(int32_t currentTicks, int32_t targetTicks) {
    if (targetTicks <= 0) return VELOCIDADE_MIN_RPM;

    float distPercorridaMm = currentTicks * MM_POR_PULSO;
    float distRestanteMm = (targetTicks - currentTicks) * MM_POR_PULSO;

    float rpmAlvo = VELOCIDADE_CRUZEIRO_RPM;

    // Rampa de subida (Aceleração)
    if (distPercorridaMm < RAMPA_ACEL_DIST_MM) {
        float fatorAcel = distPercorridaMm / RAMPA_ACEL_DIST_MM;
        rpmAlvo = VELOCIDADE_MIN_RPM + (VELOCIDADE_CRUZEIRO_RPM - VELOCIDADE_MIN_RPM) * fatorAcel;
    }
    // Rampa de descida (Desaceleração)
    else if (distRestanteMm < RAMPA_DESACEL_DIST_MM) {
        float fatorDesacel = distRestanteMm / RAMPA_DESACEL_DIST_MM;
        if (fatorDesacel < 0.0f) fatorDesacel = 0.0f;
        rpmAlvo = VELOCIDADE_MIN_RPM + (VELOCIDADE_CRUZEIRO_RPM - VELOCIDADE_MIN_RPM) * fatorDesacel;
    }

    if (rpmAlvo < VELOCIDADE_MIN_RPM) rpmAlvo = VELOCIDADE_MIN_RPM;
    return rpmAlvo;
}

float calcularRPMTrapezoidalCurva(int32_t currentTicks, int32_t targetTicks, float anguloTotalGraus) {
    if (targetTicks <= 0) return VELOCIDADE_MIN_PIVO_RPM;

    float arcoPercorridoMm = currentTicks * MM_POR_PULSO;
    float grausPercorridos = (arcoPercorridoMm / (PI * DIST_RODAS_MM)) * 360.0f;
    float grausRestantes = anguloTotalGraus - grausPercorridos;

    float rpmAlvo = VELOCIDADE_GIRO_RPM;

    if (grausPercorridos < RAMPA_CURVA_ACEL_GRAUS) {
        float fator = grausPercorridos / RAMPA_CURVA_ACEL_GRAUS;
        rpmAlvo = VELOCIDADE_MIN_PIVO_RPM + (VELOCIDADE_GIRO_RPM - VELOCIDADE_MIN_PIVO_RPM) * fator;
    } else if (grausRestantes < RAMPA_CURVA_DESACEL_GRAUS) {
        float fator = grausRestantes / RAMPA_CURVA_DESACEL_GRAUS;
        if (fator < 0.0f) fator = 0.0f;
        rpmAlvo = VELOCIDADE_MIN_PIVO_RPM + (VELOCIDADE_GIRO_RPM - VELOCIDADE_MIN_PIVO_RPM) * fator;
    }

    if (rpmAlvo < VELOCIDADE_MIN_PIVO_RPM) rpmAlvo = VELOCIDADE_MIN_PIVO_RPM;
    return rpmAlvo;
}

// =========================================================================
// MÁQUINA DE ESTADOS PRINCIPAL
// =========================================================================
static void iniciarRegistroSegundo(uint8_t lado, uint8_t tipo);
static void registrarCorteSegundo(int32_t t1, int32_t t2, float yawReal);
static void finalizarRegistroSegundo(uint8_t status);

void iniciarMovimentoReta(float distanciaMm, int sentido = 1) {
    // O alvo de ticks inclui a antecipacao: o robo desliza ~20 mm depois do
    // corte, entao paramos antes para a posicao final bater na distancia nominal.
    g_targetTicks = ticksParaMm(distanciaMm - RETA_ANTECIPACAO_MM);
    g_emLinhaReta = true;
    g_sentidoReta = (sentido < 0) ? -1 : 1;
    encoders.reset();
    pid1.reset();
    pid2.reset();
    imu.resetYaw(); // Zera a orientação de referência para a reta
    g_yawStartSeg = 0.0f;
    g_yawStartGlobal = yawGlobalAtivo(); // referencia global da reta (imutavel durante o segmento)
    g_yawPrevAmostra = 0.0f; // o rumo global (g_yawAbs) é acumulado entre segmentos
    g_odomLastT1 = encoders.getTicksM1(); // re-sincroniza a odometria com o reset
    g_odomLastT2 = encoders.getTicksM2();
    g_inerciaImu = 0.0f;   // a inercia e' de cada segmento
    g_inerciaOdom = 0.0f;
    g_yawIntegralReta = 0.0f;
    g_desbalStartTime = 0;
    subEstado = SUB_EM_MOVIMENTO;
    iniciarRegistroSegundo(g_segAtual, 0);
    Serial.printf("\n[V6-RETA] Segmento %u de %u | Dist: %.1f mm | Sentido: %s | Alvo: %ld ticks\n",
                  (unsigned)g_segAtual, (unsigned)totalSegmentosExecucao(), distanciaMm,
                  sentido > 0 ? "frente" : "re", (long)g_targetTicks);
}

void iniciarMovimentoCurva(float anguloGraus, int sentido) {
    g_anguloTotalGraus = anguloGraus;
    g_sentidoGiro = sentido;
    g_targetTicks = ticksParaArcoPivo(anguloGraus);
    g_emLinhaReta = false;
    encoders.reset();
    pid1.reset();
    pid2.reset();
    imu.resetYaw(); // Zera o acumulador de yaw
    g_yawStartSeg = imu.getYawAngleDeg(); // Captura o valor exato no instante zero
    g_yawStartGlobal = yawGlobalAtivo();
    g_yawPrevAmostra = 0.0f;
    g_odomLastT1 = encoders.getTicksM1(); // re-sincroniza a odometria com o reset
    g_odomLastT2 = encoders.getTicksM2();
    g_inerciaImu = 0.0f;   // a inercia e' de cada segmento
    g_inerciaOdom = 0.0f;
    g_yawIntegralReta = 0.0f;
    g_desbalStartTime = 0;
    subEstado = SUB_EM_MOVIMENTO;
    iniciarRegistroSegundo(g_segAtual, 1);
    Serial.printf("\n[V6-PIVO] Segmento %u de %u | Angulo: %.1f deg (%s) | Alvo: %ld ticks/roda\n",
                  (unsigned)g_segAtual, (unsigned)totalSegmentosExecucao(), anguloGraus,
                  (sentido > 0) ? "ANTI-HORARIO" : "HORARIO", (long)g_targetTicks);
}

// ─────────────────────────────────────────────────────────────────────────────
// Resumo por segmento (Etapa 3 do plano)
//
// A fonte única é o gravador (telemetry_recorder.h): ele guarda o resumo em
// voo e expõe o último finalizado. A telemetria remota publica esse resumo e
// o dump Serial/WS envia a tabela completa. Manter o estado no gravador evita
// duplicar globals e economiza DRAM no ESP32.
// ─────────────────────────────────────────────────────────────────────────────
static void iniciarRegistroSegundo(uint8_t lado, uint8_t tipo) {
    recorder.iniciarSegmento(millis(), lado, tipo);
}

static void registrarCorteSegundo(int32_t t1, int32_t t2, float yawReal) {
    recorder.registrarCorte(millis(), abs(t1), abs(t2), yawReal);
}

static void finalizarRegistroSegundo(uint8_t status) {
    recorder.finalizarSegmento(millis(),
                              abs(encoders.getTicksM1()),
                              abs(encoders.getTicksM2()),
                              g_yawAbs + g_inerciaTotal,
                              g_vbat, status);
}

// =========================================================================
// REANCORAGEM DE TRAJETORIA
// =========================================================================
// Unico ponto que zera os referenciais de rumo/odometria/inercia, a
// instrumentacao de diagnostico e arma a FSM. Antes eram 6 blocos copiados,
// e o reinicio por Serial do ESTADO_CONCLUIDO não reancorava nada (o segundo
// quadrado consecutivo herdava o rumo do anterior).
//
// Ancora o referencial de rumo: a deriva do giroscopio acumulada enquanto o
// robo fica parado (tipicamente 2-3 graus) apareceria como erro lateral.
void reancorarTrajetoria() {
    recorder.clear();
    g_yawAbs = 0.0f;
    g_yawOdom = 0.0f;
    g_yawFundido = 0.0f;
    g_inerciaTotal = 0.0f;
    g_yawStartGlobal = 0.0f;
    g_yawIntegralReta = 0.0f;
    g_odomSoma = 0;
    g_odomCiclos = 0;
    if (g_missaoAtiva.n == 0) {
        missaoDefault(g_missaoAtiva);
    }
    g_segAtual = 1;
    g_sentidoReta = 1;
    g_emLinhaReta = (missaoExecucaoSeg(1).tipo == MISSAO_TIPO_RETA);
    subEstado = SUB_INICIAR_SEGMENTO;
    estadoAtual = ESTADO_EXECUTANDO_TRAJETORIA;
}

// Prepara a execucao da missao ativa (start/reset) e arma a FSM.
static void iniciarMissaoAtiva() {
    g_execDiagnostico = false;
    reancorarTrajetoria();
}

// Diagnostico: execucao temporaria de 1 segmento, sem tocar na missao ativa
// nem no rascunho.
static void iniciarDiagnostico(uint8_t tipo, float valor, int8_t sentido) {
    g_diagSeg.valor = valor;
    g_diagSeg.tipo = tipo;
    g_diagSeg.sentido = sentido;
    g_diagSeg.flags = 0;
    g_execDiagnostico = true;
    reancorarTrajetoria();
}

// Integra o rumo (IMU + odometria de ticks com sinal).
//
// naPausa = false: alimenta o rumo global (g_yawAbs/g_yawOdom), usado pelo
//   controle e pelo mapa.
// naPausa = true : alimenta os acumuladores de INERCIA (g_inerciaImu/
//   g_inerciaOdom) — o giro que o robo ainda faz depois de os motores
//   pararem. Fora do rumo global de proposito (a IMU deriva ao parar).
void integrarRumo(uint32_t now, float dt, bool naPausa) {
    g_lastLoopTime = now;

    float deltaImu = 0.0f;
    if (imu.isInitialized()) {
        imu.update(dt);
        float yawAmostra = imu.getYawAngleDeg();
        float delta = yawAmostra - g_yawPrevAmostra;
        deltaImu = delta;
        if (naPausa) { g_inerciaImu += delta; g_inerciaTotal += delta; }
        else g_yawAbs += delta;
        g_yawPrevAmostra = yawAmostra;
    }

    int32_t s1 = encoders.getTicksM1();
    int32_t s2 = encoders.getTicksM2();
    int32_t d1 = s1 - g_odomLastT1;
    int32_t d2 = s2 - g_odomLastT2;
    float dOdo = 0.0f;
    // Se os contadores foram zerados (novo segmento), re-sincroniza sem integrar.
    if (abs(d1) < 10000 && abs(d2) < 10000) {
        dOdo = ticksDeltaParaGraus(d1, d2);
        if (naPausa) g_inerciaOdom += dOdo; else g_yawOdom += dOdo;
        g_odomCiclos++;
        g_odomSoma += (d1 - d2);
    }
    if (!naPausa) {
        g_yawFundido = atualizarYawComplementar(g_yawFundido, deltaImu, dOdo,
                                                pesoOdomAdaptativo(g_emLinhaReta));
    }
    g_odomLastT1 = s1;
    g_odomLastT2 = s2;
}

// =========================================================================
// RPM FORA DO CONTROLE
// =========================================================================
// processarControleMovimento() e' o unico ponto que chama encoders.updateSpeed().
// Nas pausas e em AGUARDO isso nao acontece, entao o RPM da telemetria ficaria
// congelado no ultimo valor (visivel por segundos). Aqui o RPM decai na cadencia
// do laco, igual ao comportamento real dos motores.
static bool     _controleAtualizouRpm = false;
static uint32_t _ultimaAtualizacaoRpmLivre = 0;

void atualizarRpmForaDeControle(uint32_t now) {
    if (_ultimaAtualizacaoRpmLivre == 0) { _ultimaAtualizacaoRpmLivre = now; return; }
    float dt = (now - _ultimaAtualizacaoRpmLivre) / 1000.0f;
    if (dt < (CONTROL_LOOP_MS / 1000.0f)) return;
    _ultimaAtualizacaoRpmLivre = now;
    encoders.updateSpeed(dt);
}

void processarControleMovimento(uint32_t now) {
    float dt = (now - g_lastLoopTime) / 1000.0f;
    encoders.updateSpeed(dt);
    _controleAtualizouRpm = true;   // o laço não precisa decair o RPM neste ciclo
    integrarRumo(now, dt, false);

    // RPM alvo instantaneo começa zerado: se o ramo de emergencia fizer return
    // antes do perfil trapezoidal, a telemetria nao publica um valor velho.
    g_rpmAlvo = 0.0f;

    float rpm1 = encoders.getRPM1();
    float rpm2 = encoders.getRPM2();

    int32_t t1 = abs(encoders.getTicksM1());
    int32_t t2 = abs(encoders.getTicksM2());
    int32_t avgTicks = (t1 + t2) / 2;

    float yawAtual = imu.getYawAngleDeg();         // valor bruto com sinal
    float deltaYaw = yawAtual - g_yawStartSeg;      // ângulo EFETIVAMENTE girado desde o início deste segmento
    float yawError = deltaYaw;                      // erro relativo ao início do segmento
    // Item 3: com a fusao ativa, o erro de rumo da reta usa o rumo fundido
    // (IMU + odometria) desde o inicio do segmento, em vez do yaw local puro.
    if (FUSAO_SENSORIAL_ATIVA && imu.isInitialized() && g_emLinhaReta) {
        yawError = normalizarAngulo180(yawGlobalAtivo() - g_yawStartGlobal);
    }
    float yawAbs   = fabsf(deltaYaw);               // magnitude real da rotação executada

    // 1. Critério de Parada (robo_matematica.h)
    bool atingiuMeta = g_emLinhaReta
        ? atingiuMetaReta(avgTicks, g_targetTicks)
        : atingiuMetaPivo(avgTicks, yawAbs, g_targetTicks, g_anguloTotalGraus,
                          imu.isInitialized());

    if (atingiuMeta) {
    // Registra o corte exato, antes da inércia e da frenagem (Etapa 3).
    registrarCorteSegundo(encoders.getTicksM1(), encoders.getTicksM2(),
                         g_yawAbs + g_inerciaTotal);
#if FRENAGEM_ATIVA
        // O pulso de frenagem deve ser OPPOSTO ao movimento de cada roda:
        // - Reta: as duas giram para frente -> ré nas duas (1400 us).
        // - Pivo: M1 frente / M2 ré (ou o inverso) -> frenar M1 com ré e M2
        //   com frente. Aplicar 1400 nas duas acelerava a roda que já ia em ré,
        //   fazendo o giro AUMENTAR ~2° em vez de parar.
        uint32_t pwmFren1, pwmFren2;
        if (g_emLinhaReta) {
            uint32_t pwmOpostoReta = (g_sentidoReta > 0)
                ? FRENAGEM_PWM_US
                : (2 * ESC_NEUTRO_US - FRENAGEM_PWM_US);
            pwmFren1 = pwmOpostoReta;
            pwmFren2 = pwmOpostoReta;
        } else if (g_sentidoGiro > 0) {
            pwmFren1 = FRENAGEM_PWM_US;                              // M1 vinha em frente -> ré
            pwmFren2 = 2 * ESC_NEUTRO_US - FRENAGEM_PWM_US;           // M2 vinha em ré -> frente
        } else {
            pwmFren1 = 2 * ESC_NEUTRO_US - FRENAGEM_PWM_US;           // M1 vinha em ré -> frente
            pwmFren2 = FRENAGEM_PWM_US;                              // M2 vinha em frente -> ré
        }
        motors.setMicrosecondsM1(pwmFren1);
        motors.setMicrosecondsM2(pwmFren2);
        g_lastPwm1 = pwmFren1;
        g_lastPwm2 = pwmFren2;
        subEstado = SUB_FRENAGEM;
        g_frenagemStartTime = now;
        Serial.printf("[V6-FREN] Corte. Frenagem M1=%u M2=%u us por %d ms. Ticks: (%ld, %ld)\n",
                      pwmFren1, pwmFren2, FRENAGEM_TEMPO_MS,
                      encoders.getTicksM1(), encoders.getTicksM2());
#else
        motors.stopAll();
        g_lastPwm1 = ESC_NEUTRO_US;
        g_lastPwm2 = ESC_NEUTRO_US;
        subEstado = SUB_PAUSA_ESTABILIZACAO;
        g_pausaStartTime = now;
#endif
        Serial.printf("[V6-STOP] Segmento concluido. Ticks: (%ld, %ld) | Yaw IMU: %+.1f deg. Pausando %d ms...\n",
                      encoders.getTicksM1(), encoders.getTicksM2(), imu.getYawAngleDeg(), PAUSA_ENTRE_MOVIMENTOS_MS);
        return;
    }

    // 2. Checagem de Desbalanceamento / Roda Travada (Stall) em Ambos os Modos
    float diffRpm = abs(abs(rpm1) - abs(rpm2));
    float rpmRef = g_emLinhaReta ? VELOCIDADE_CRUZEIRO_RPM : VELOCIDADE_GIRO_RPM;

    if (avgTicks > (g_targetTicks / 10) && diffRpm > (rpmRef * (DESBAL_MAX_PORCENT / 100.0f))) {
        if (g_desbalStartTime == 0) g_desbalStartTime = now;
        if (now - g_desbalStartTime > DESBAL_TIMEOUT_MS) {
        Serial.printf("\n[EMERGENCIA] Desbalanceamento/Stall detectado! M1: %.1f RPM | M2: %.1f RPM | Diff: %.1f\n",
                      rpm1, rpm2, diffRpm);
        finalizarRegistroSegundo(1);
        motors.stopAll();
            g_lastPwm1 = ESC_NEUTRO_US;
            g_lastPwm2 = ESC_NEUTRO_US;
            estadoAtual = ESTADO_EMERGENCIA;
            return;
        }
    } else {
        g_desbalStartTime = 0;
    }

    // 3. Cálculo de Velocidade via Perfil Trapezoidal
    float targetRpmM1 = 0.0f;
    float targetRpmM2 = 0.0f;

    float fatorVbat = COMPENSACAO_VBAT_ATIVA ? calcularFatorVbat(g_vbat) : 1.0f;

    if (g_emLinhaReta) {
        float rpmTrapezio = calcularRPMTrapezoidalReta(avgTicks, g_targetTicks);
        targetRpmM1 = aplicarTrimRpm(g_sentidoReta * rpmTrapezio, TRIM_RODA_M1);
        targetRpmM2 = aplicarTrimRpm(g_sentidoReta * rpmTrapezio, TRIM_RODA_M2);

        float out1 = pid1.compute(targetRpmM1, rpm1, dt, fatorVbat);
        float out2 = pid2.compute(targetRpmM2, rpm2, dt, fatorVbat);

        // Sincronismo Cruzado Híbrido: Encoders + Correção Giroscópica da IMU
        float sync_error = (float)(encoders.getTicksM1() - encoders.getTicksM2());
        float sync_corr = sync_error * K_SYNC;

        // Se a IMU estiver ativa, adiciona compensação de guinada (Yaw) para travar o rumo reto
        // Revertido para += em 28/12/2026: com -= as 4 retas desviaram +38 a +51 deg na IMU.
        if (imu.isInitialized()) {
            float corrImu = yawError * IMU_KP_YAW_RETA;
            if (IMU_KI_YAW_RETA > 0.0f) {
                // Item 2: termo integral curto com saturacao, zerado a cada reta.
                float maxInt = IMU_INT_CLAMP_US / IMU_KI_YAW_RETA;
                g_yawIntegralReta = atualizarIntegralYaw(g_yawIntegralReta, yawError, dt, maxInt);
                corrImu += g_yawIntegralReta * IMU_KI_YAW_RETA;
            }
            sync_corr += corrImu;
        }

        if (sync_corr > SYNC_CLAMP_US) sync_corr = SYNC_CLAMP_US;
        if (sync_corr < -SYNC_CLAMP_US) sync_corr = -SYNC_CLAMP_US;

        out1 -= sync_corr;
        out2 += sync_corr;

        motors.setMicrosecondsM1((uint32_t)out1);
        motors.setMicrosecondsM2((uint32_t)out2);
        g_lastPwm1 = (uint32_t)out1;
        g_lastPwm2 = (uint32_t)out2;
    } else {
        // Na curva pivô, o perfil trapezoidal desacelera conforme se aproxima dos 90° lidos pela IMU
        int32_t progressoTicks = avgTicks;
        if (imu.isInitialized() && g_anguloTotalGraus > 0.0f) {
            // Usa yawAbs (magnitude do erro relativo) para mapear o progresso da curva
            progressoTicks = (int32_t)((yawAbs / g_anguloTotalGraus) * (float)g_targetTicks);
        }

        float rpmTrapezio = calcularRPMTrapezoidalCurva(progressoTicks, g_targetTicks,
                                                        g_anguloTotalGraus);
        targetRpmM1 = (g_sentidoGiro > 0) ?  rpmTrapezio : -rpmTrapezio;
        targetRpmM2 = (g_sentidoGiro > 0) ? -rpmTrapezio :  rpmTrapezio;

        float out1 = pid1.compute(targetRpmM1, rpm1, dt, fatorVbat);
        float out2 = pid2.compute(targetRpmM2, rpm2, dt, fatorVbat);

        // Sincronismo Cruzado em Pivô (apenas encoders):
        // A IMU já atua no pivô pelo critério de parada e pelo mapeamento do perfil trapezoidal.
        float sync_error_pivot = (float)(t1 - t2);
        float sync_corr = sync_error_pivot * K_SYNC;

        if (sync_corr > SYNC_CLAMP_PIVO_US) sync_corr = SYNC_CLAMP_PIVO_US;
        if (sync_corr < -SYNC_CLAMP_PIVO_US) sync_corr = -SYNC_CLAMP_PIVO_US;

        if (g_sentidoGiro > 0) {
            out1 -= sync_corr;
            out2 -= sync_corr;
        } else {
            out1 += sync_corr;
            out2 += sync_corr;
        }

        motors.setMicrosecondsM1((uint32_t)out1);
        motors.setMicrosecondsM2((uint32_t)out2);
        g_lastPwm1 = (uint32_t)out1;
        g_lastPwm2 = (uint32_t)out2;
    }

    // O RPM alvo que a telemetria deve reportar e' o do perfil trapezoidal
    // (rampa 20->55 RPM na reta, 20->25 no pivo), nao o fixo de cruzeiro/giro.
    g_rpmAlvo = (fabsf(targetRpmM1) + fabsf(targetRpmM2)) / 2.0f;
}

// =========================================================================
// TELEMETRIA SEM FIO (WEBSOCKET)
// =========================================================================
void enviarTelemetria(uint32_t now) {
    if (!g_wifiOk || !wirelessTelem.hasClients()) return;

    // Taxa adaptativa: alta durante o movimento (analise de pico/rampa/corte),
    // baixa em repouso (so para o dashboard nao congelar).
    bool emMovimento = (estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA);
    uint32_t intervalo = emMovimento ? TELEM_INTERVAL_MOV_MS : TELEM_INTERVAL_IDLE_MS;
    if (now - g_lastTelemTime < intervalo) return;
    g_lastTelemTime = now;

    // Lê valores atuais dos sensores
    float rpm1 = encoders.getRPM1();
    float rpm2 = encoders.getRPM2();
    int32_t t1  = abs(encoders.getTicksM1());
    int32_t t2  = abs(encoders.getTicksM2());
    float yaw   = imu.isInitialized() ? imu.getYawAngleDeg() : 0.0f;

    // Determina estado como string
    const char* estadoStr = "AGUARDO";
    if (estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA) estadoStr = g_emLinhaReta ? "RETA" : "PIVO";
    else if (estadoAtual == ESTADO_CONCLUIDO) {
        estadoStr = "CONCLUIDO";
        rpm1 = 0.0f; // Zera leitura residual do filtro EMA com motor parado
        rpm2 = 0.0f;
    }
    else if (estadoAtual == ESTADO_EMERGENCIA) {
        estadoStr = "EMERGENCIA";
        rpm1 = 0.0f;
        rpm2 = 0.0f;
    }
    else if (estadoAtual == ESTADO_FALHA_HARDWARE) {
        estadoStr = "FALHA";
        rpm1 = 0.0f;
        rpm2 = 0.0f;
    }
    else if (estadoAtual == ESTADO_ARMANDO_ESC) {
        estadoStr = "ARMANDO";
        rpm1 = 0.0f;
        rpm2 = 0.0f;
    }

    TelemetryPacket pkt;
    pkt.ts         = now;
    pkt.estado     = estadoStr;
    pkt.lado       = g_segAtual;
    pkt.totalLados = totalSegmentosExecucao();
    pkt.yaw        = yaw;
    pkt.yawAbs     = yawGlobalAtivo(); // rumo global integrado (anti-horario = positivo)
    pkt.yawOdom    = g_yawOdom;        // rumo global por odometria (fonte independente)
    pkt.yawFundido = g_yawFundido;     // filtro complementar 1D
    pkt.diverg     = yawGlobalAtivo() - g_yawOdom;
    pkt.gyroBias   = g_gyroBiasDps;
    pkt.odomSoma   = g_odomSoma;
    pkt.odomCiclos = g_odomCiclos;
    pkt.inercia    = g_inerciaImu;
    pkt.inerciaOdom = g_inerciaOdom;
    pkt.yawReal    = yawGlobalAtivo() + g_inerciaTotal; // rumo real (cortes + todas as inercias)
    pkt.rpm1       = rpm1;
    pkt.rpm2       = rpm2;
    pkt.ticks1     = t1;
    pkt.ticks2     = t2;
    pkt.ticksAlvo  = g_targetTicks;
    pkt.pwm1       = g_lastPwm1;
    pkt.pwm2       = g_lastPwm2;
    // Fora de execucao o alvo e' zero (senao a telemetria publica o ultimo
    // valor do perfil, ex.: 55 RPM com o robo parado).
    pkt.rpmAlvo    = (estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA) ? g_rpmAlvo : 0.0f;
    pkt.vbat       = g_vbat;
    pkt.vbatNivel  = g_vbatNivel;
    pkt.loopMaxMs  = g_loopMaxMs;
    pkt.secMs      = g_secMaxUs / 1000.0f;   // pior bloco desde a última amostra
    pkt.secId      = g_secId;                // 1 Wi-Fi, 2 telemetria (fila), 3 gravador,
                                             // 4 bateria, 5 controle/FSM
    // Resumo do segmento finalizado (Etapa 3); nulo = sem resumo novo.
        const RecSegmento* rs = recorder.ultimoResumo();
        if (rs) {
            pkt.resumoTs        = rs->tsEst;
            pkt.resumoTsInicio  = rs->tsInicio;
            pkt.resumoTsCorte   = rs->tsCorte;
            pkt.resumoTsEst     = rs->tsEst;
            pkt.resumoLado      = rs->lado;
            pkt.resumoTipo      = rs->tipo;
            pkt.resumoStatus    = rs->status;
            pkt.resumoCorte1    = rs->ticksCorte1;
            pkt.resumoCorte2    = rs->ticksCorte2;
            pkt.resumoEst1      = rs->ticksEst1;
            pkt.resumoEst2      = rs->ticksEst2;
            pkt.resumoYawCorte  = rs->yawCorte_x10 / 10.0f;
            pkt.resumoYawEst    = rs->yawEst_x10 / 10.0f;
            pkt.resumoInercia   = rs->inercia_x10 / 10.0f;
            pkt.resumoVbat      = rs->vbat_x100 / 100.0f;
        } else {
            pkt.resumoTs = 0;
            pkt.resumoTsInicio = 0;
            pkt.resumoTsCorte = 0;
            pkt.resumoTsEst = 0;
            pkt.resumoLado = 0;
            pkt.resumoTipo = 0;
            pkt.resumoStatus = 0;
            pkt.resumoCorte1 = pkt.resumoCorte2 = 0;
            pkt.resumoEst1 = pkt.resumoEst2 = 0;
            pkt.resumoYawCorte = pkt.resumoYawEst = pkt.resumoInercia = 0.0f;
            pkt.resumoVbat = -1.0f;
        }

    // Enfileira para a tarefa de rede: o laço nao escreve no socket.
    wirelessTelem.agendarTelemetria(pkt);
    g_loopMaxMs = 0;   // a janela recomeça na próxima amostra
    g_secMaxUs = 0;
    g_secId    = 0;
}

// =========================================================================
// MONITOR DE BATERIA (LiPo 2S)
// =========================================================================
// Le a tensao, publica na telemetria e, se critica, corta os motores.
// A leitura e' feita aqui (e nao dentro de enviarTelemetria) para que o
// intervalo seja fixo (VBAT_LEITURA_MS), independente da taxa de telemetria.
void monitorarBateria(uint32_t now) {
    if (!battery.isEnabled()) { g_vbat = -1.0f; g_vbatNivel = 0; return; }

    g_vbat = battery.readVolts();
    if (g_vbat < 0.0f) return;
    g_vbatNivel = battery.nivel();

    // Aviso periodico no Serial (nao inunda: 1x/2 s)
    if (g_vbatNivel >= 1 && now - g_vbatUltimoAviso >= 2000) {
        g_vbatUltimoAviso = now;
        Serial.print(F("[BATERIA] "));
        Serial.print(g_vbat, 2);
        Serial.print(F(" V (adc "));
        Serial.print(battery.lastAdc(), 0);
        Serial.print(F(") — "));
        Serial.println(g_vbatNivel == 2 ? F("CRITICO! Cortando motores.")
                                       : F("atencao (limiar 7,0 V)."));
    }

    // Corte de seguranca: abaixo do limiar, para os motores e encerra a
    // trajetoria. A LiPo 2S abaixo de 3,30 V/celula e' danificada.
    if (g_vbatNivel == 2 && estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA) {
        finalizarRegistroSegundo(1);
        motors.stopAll();
        g_lastPwm1 = ESC_NEUTRO_US;
        g_lastPwm2 = ESC_NEUTRO_US;
        estadoAtual = ESTADO_EMERGENCIA;
        Serial.println(F("\n[BATERIA] Tensao critica! Trajetoria interrompida."));
    }
}

// =========================================================================
// TELEMETRIA ESP-NOW (redundancia/alternativa ao Wi-Fi)
// =========================================================================
// Serializa o mesmo pacote em JSON e envia ao gateway ESP32.
// Executada pela tarefa de rede (registrada com setHookEspNow), nao pelo
// laço: esp_now_send tambem escreve no radio e pode bloquear.
void enviarTelemEspNow() {
    uint32_t now = millis();
    if (!g_espnowOk) return;
    // Mesma taxa adaptativa da telemetria WebSocket (20 Hz em movimento,
    // 2 Hz em repouso).
    bool emMovimento = (estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA);
    uint32_t intervalo = emMovimento ? TELEM_INTERVAL_MOV_MS : TELEM_INTERVAL_IDLE_MS;
    if (now - g_lastEspnowTelem < intervalo) return;
    g_lastEspnowTelem = now;

    float rpm1 = encoders.getRPM1();
    float rpm2 = encoders.getRPM2();
    int32_t t1  = abs(encoders.getTicksM1());
    int32_t t2  = abs(encoders.getTicksM2());
    float yaw   = imu.isInitialized() ? imu.getYawAngleDeg() : 0.0f;

    const char* estadoStr = "AGUARDO";
    if (estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA) estadoStr = g_emLinhaReta ? "RETA" : "PIVO";
    else if (estadoAtual == ESTADO_CONCLUIDO)   estadoStr = "CONCLUIDO";
    else if (estadoAtual == ESTADO_EMERGENCIA)  estadoStr = "EMERGENCIA";
    else if (estadoAtual == ESTADO_FALHA_HARDWARE) estadoStr = "FALHA";
    else if (estadoAtual == ESTADO_ARMANDO_ESC) estadoStr = "ARMANDO";

    // JSON da telemetria ESP-NOW. O limite do ESP-NOW e' 250 bytes e
    // EspNowLink::sendTelemetry nunca trunca (JSON cortado virava lixo no
    // gateway). O formato completo (com yawReal e vbat) cabe em ~235 bytes
    // no uso normal; se algum dia passar de 249, monta o formato reduzido
    // (todos os campos do CSV do gateway, ~236 bytes mesmo no pior caso).
    float yawGlobal  = yawGlobalAtivo();
    float divergencia = yawGlobal - g_yawOdom;
    float yawReal    = yawGlobal + g_inerciaTotal;
    float rpmAlvo    = emMovimento ? g_rpmAlvo : 0.0f;
    const int LIMITE = ESPNOW_MAX_PAYLOAD - 1;

    char buf[300];
    int n = snprintf(buf, sizeof(buf),
        "{\"ts\":%lu,\"st\":\"%s\",\"sd\":%d,\"of\":%d,\"yaw\":%.2f,\"yawAbs\":%.2f,"
        "\"yawOdom\":%.2f,\"diverg\":%.2f,\"gyroBias\":%.3f,\"yawReal\":%.2f,"
        "\"r1\":%.1f,\"r2\":%.1f,\"t1\":%ld,\"t2\":%ld,\"tg\":%ld,"
        "\"w1\":%u,\"w2\":%u,\"rt\":%.1f,\"vbat\":%.2f}",
        (unsigned long)now, estadoStr, g_segAtual, totalSegmentosExecucao(), yaw, yawGlobal,
        g_yawOdom, divergencia, g_gyroBiasDps, yawReal,
        rpm1, rpm2, (long)t1, (long)t2, (long)g_targetTicks,
        (unsigned)g_lastPwm1, (unsigned)g_lastPwm2, rpmAlvo, g_vbat);

    if (n > 0 && n > LIMITE) {
        n = snprintf(buf, sizeof(buf),
            "{\"ts\":%lu,\"st\":\"%s\",\"sd\":%d,\"of\":%d,\"yaw\":%.2f,\"yawAbs\":%.2f,"
            "\"yawOdom\":%.2f,\"diverg\":%.2f,\"gyroBias\":%.3f,"
            "\"r1\":%.1f,\"r2\":%.1f,\"t1\":%ld,\"t2\":%ld,\"tg\":%ld,"
            "\"w1\":%u,\"w2\":%u,\"rt\":%.1f}",
            (unsigned long)now, estadoStr, g_segAtual, totalSegmentosExecucao(), yaw, yawGlobal,
            g_yawOdom, divergencia, g_gyroBiasDps,
            rpm1, rpm2, (long)t1, (long)t2, (long)g_targetTicks,
            (unsigned)g_lastPwm1, (unsigned)g_lastPwm2, rpmAlvo);
    }

    if (n > 0 && n <= LIMITE) espnow.sendTelemetry(buf);
}

// Hook de dump por ESP-NOW: chamado pela tarefa de rede (nunca pelo loop).
void enviarDumpEspNow(const char* linha) {
    if (g_espnowOk && linha) espnow.sendTelemetry(linha);
}

// =========================================================================
// GRAVADOR DE TELEMETRIA EM RAM (replay para testes sem cabo serial)
// =========================================================================
uint8_t codigoEstadoRecorder() {
    switch (estadoAtual) {
        case ESTADO_FALHA_HARDWARE:     return REC_EST_FALHA;
        case ESTADO_ARMANDO_ESC:        return REC_EST_ARMANDO;
        case ESTADO_AGUARDO_INICIO:     return REC_EST_AGUARDO;
        case ESTADO_EXECUTANDO_TRAJETORIA: return g_emLinhaReta ? REC_EST_RETA : REC_EST_PIVO;
        case ESTADO_CONCLUIDO:          return REC_EST_CONCLUIDO;
        case ESTADO_EMERGENCIA:         return REC_EST_EMERGENCIA;
        default:                        return REC_EST_AGUARDO;
    }
}

void gravarAmostraRecorder(uint32_t now) {
    // Não grava o estado CONCLUIDO/EMERGENCIA repetido: sem isso o buffer
    // circular (100 s) enche de amostras idênticas e descarta o teste real.
    static uint32_t _ultimoMov = 0;
    if (estadoAtual == ESTADO_CONCLUIDO || estadoAtual == ESTADO_EMERGENCIA) {
        // Grava no máximo 1 amostra de estado final a cada 2 s
        if (now - _ultimoMov < 2000) return;
        _ultimoMov = now;
    }

    float rpm1 = encoders.getRPM1();
    float rpm2 = encoders.getRPM2();
    int32_t t1  = abs(encoders.getTicksM1());
    int32_t t2  = abs(encoders.getTicksM2());
    float yaw   = imu.isInitialized() ? imu.getYawAngleDeg() : 0.0f;
    float rpmAlvo = (estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA) ? g_rpmAlvo : 0.0f;

    recorder.sample(now, codigoEstadoRecorder(), (uint8_t)g_segAtual,
                   yaw, yawGlobalAtivo(), g_yawOdom, yawGlobalAtivo() - g_yawOdom, g_gyroBiasDps,
                   yawGlobalAtivo() + g_inerciaTotal,
                   rpm1, rpm2, t1, t2, g_targetTicks,
                   g_lastPwm1, g_lastPwm2, rpmAlvo);
}

// =========================================================================
// SETUP
// =========================================================================
void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(1000);

    Serial.println("\n==============================================");
    Serial.println("  ROBO 2WD - ESP32 V6 (missoes parametrizaveis)");
    Serial.println("==============================================");
    Serial.printf("Periféricos: MCPWM (1MHz) + PCNT (4x Hardware)\n");
    Serial.printf("PPR Efetivo: %.0f | Dist/Pulso: %.4f mm\n", PPR_EFETIVO, MM_POR_PULSO);
    Serial.printf("Perfil de Velocidade: Trapezoidal (Acel: %.0fmm, Desacel: %.0fmm)\n",
                  RAMPA_ACEL_DIST_MM, RAMPA_DESACEL_DIST_MM);
    Serial.println("----------------------------------------------");

    // 1. Inicializacao Estrita do Hardware com aborto seguro
    bool pcntOk = encoders.begin();
    bool mcpwmOk = motors.begin();

    if (!pcntOk || !mcpwmOk) {
        Serial.println("\n[ERRO CRITICO] Falha na inicializacao dos perifericos de hardware!");
        if (!pcntOk)  Serial.println(" -> Falha ao alocar unidades PCNT (Pulse Counter).");
        if (!mcpwmOk) Serial.println(" -> Falha ao configurar Timer/Geradores MCPWM.");
        Serial.println("[SISTEMA BLOQUEADO] Para seguranca, a operacao foi abortada.");
        estadoAtual = ESTADO_FALHA_HARDWARE;
        return; // Fica travado no loop() sem acionar motores
    }

    Serial.println("[OK] MCPWM e PCNT inicializados com sucesso.");

    // 2. Inicializacao e Calibracao da IMU Bosch BMI160
    if (imu.begin()) {
        Serial.println("[OK] IMU BMI160 detectada com sucesso (Chip ID 0xD1).");
        Serial.println("[IMU] Calibrando giroscopio estatico (mantenha o robo parado)...");
        imu.calibrateGyro(150);
        Serial.println("[OK] Calibracao de Giroscopio concluida!");

        // Autoteste de calibragem: com o corpo parado, a taxa de yaw deve ser ~0.
        // Usa a taxa SEM a zona morta de ruido (getRawYawRateDps), que e' justamente
        // o que a zona morta esconde. Boot contaminado (corpo em movimento na
        // calibragem) aparece aqui como bias alto.
        {
            float soma = 0.0f, pico = 0.0f;
            const int N = 200;   // 200 x 10 ms = 2 s parado
            for (int i = 0; i < N; i++) {
                float r = imu.getRawYawRateDps();
                soma += r;
                if (fabsf(r) > pico) pico = fabsf(r);
                delay(10);
            }
            g_gyroBiasDps = soma / (float)N;
            g_gyroPeakDps = pico;
            Serial.printf("[IMU] Autoteste: bias %+.3f graus/s | pico %.3f graus/s\n",
                          g_gyroBiasDps, g_gyroPeakDps);
            if (fabsf(g_gyroBiasDps) > 0.5f) {
                Serial.println("[IMU][ALERTA] Bias alto — o corpo se moveu durante o boot. "
                               "Desligue e ligue o robo parado para recalibrar.");
            }
        }
    } else {
        Serial.println("[AVISO] IMU BMI160 nao detectada no barramento I2C. Operando apenas com odometria PCNT.");
    }

    // 3. Inicialização do Wi-Fi e WebSocket (NÃO bloqueia o boot em caso de falha)
    // Fila de comandos e hooks sao ligados ANTES de begin(): a tarefa de rede
    // sobe dentro de begin() e ja pode receber comandos/dump.
    wirelessTelem.setFilaComandos(&filaComandos);
    wirelessTelem.setHookEspNow(enviarTelemEspNow);
    wirelessTelem.setHookDumpEspNow(enviarDumpEspNow);
    Serial.println("[WIFI] Conectando a rede Wi-Fi...");
    g_wifiOk = wirelessTelem.begin();
    if (g_wifiOk) {
        Serial.printf("[OK] Wi-Fi conectado! IP: %s | Dashboard: http://robo.local/\n", wirelessTelem.getIP().c_str());
    } else {
        Serial.println(F("[AVISO] Wi-Fi nao conectou. Operando sem telemetria sem fio."));
    }

    // 4. Procedimento de Armamento do ESC (antes de subscrever a task no WDT)
    Serial.printf("[STATUS] Arming ESC via MCPWM (%d ms em neutro 1500 us)...\n", ESC_ARM_TEMPO_MS);
    motors.stopAll();
    delay(ESC_ARM_TEMPO_MS);
    Serial.println("[STATUS] ESC Armado com sucesso!");

    // 5. Reconfiguracao e ativacao do Task Watchdog Timer (WDT)
    // No ESP-IDF v5, o TWDT ja vem ativo por padrao (5s). Usamos reconfigure para ajustar o timeout real.
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = WDT_TIMEOUT_SECONDS * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    esp_err_t wdt_err = esp_task_wdt_reconfigure(&wdt_config);
    if (wdt_err != ESP_OK) {
        // Fallback caso reconfigure falhe (ex: se TWDT nao estivesse inicializado)
        esp_task_wdt_init(&wdt_config);
    }
    esp_err_t add_err = esp_task_wdt_add(NULL); // Subscreve a loopTask agora que o boot terminou
    if (add_err == ESP_OK) {
        Serial.printf("[OK] Hardware Task Watchdog reconfigurado e ativo (%d segundos).\n", WDT_TIMEOUT_SECONDS);
    } else {
        Serial.printf("[AVISO] Nao foi possivel subscrever tarefa ao WDT (codigo: %d)\n", add_err);
    }

    Serial.println("\n=======================================================");
    Serial.println(" Acesse http://robo.local/ ou http://[IP]/ no browser.");
    Serial.println(" Clique em START no dashboard para iniciar a trajetória.");
    Serial.println(" (Ou aguarde 5 segundos para início automático)");
    Serial.println("=======================================================\n");

    // Missoes: boot sempre no quadrado padrao (missao default com fechamento
    // 360 no ultimo pivo). Rascunho e execucao comecam iguais a ativa.
    missaoDefault(g_missaoAtiva);
    g_missaoRascunho = g_missaoAtiva;
    g_execDiagnostico = false;
    g_segAtual = 1;
    Serial.printf("[MISSAO] Default carregada: %u segmentos (quadrado 500 mm, pivo 90 deg, fechamento 360 no ultimo).\n",
                  (unsigned)g_missaoAtiva.n);

    estadoAtual = ESTADO_AGUARDO_INICIO;
    g_pausaStartTime = millis();

    // 6. Inicialização do gravador de telemetria em RAM (replay de teste)
    recorder.begin();
    // O despejo por Serial e' feito em lotes; entre um lote e outro o gravador
    // chama esta cessao para alimentar o Task Watchdog.
    recorder.setYieldFn(cederEAlimentarWdt);
    Serial.printf("[REC] Gravador de telemetria ativo: %d amostras a %d Hz (max %.0f s).\n",
                  REC_MAX_SAMPLES, 1000 / REC_INTERVAL_MS, (float)REC_MAX_SAMPLES * REC_INTERVAL_MS / 1000.0f);
    Serial.println(F("[REC] Envie 'd' (serial) ou 'dump' (WebSocket) para despejar o buffer em CSV."));

    // 8. Monitor de bateria (divisor R1=100k/R2=47k no GPIO 34)
    battery.begin();
    battery.carregarCalibracao();   // restaura a calibragem gravada na NVS
    if (battery.isEnabled()) {
        g_vbat = battery.readVolts();
        Serial.print(F("[BATERIA] Monitor ativo no GPIO "));
        Serial.print(PIN_BATTERY_ADC);
        Serial.print(F(" | Tensao: "));
        if (g_vbat >= 0.0f) {
            Serial.print(g_vbat, 2);
            Serial.print(F(" V (adc "));
            Serial.print(battery.lastAdc(), 0);
            Serial.print(F(", limiar atencao "));
            Serial.print(VBAT_LIMIAR_ATENCAO, 1);
            Serial.print(F(" V / corte "));
            Serial.print(VBAT_LIMIAR_CORTE, 1);
            Serial.println(F(" V)"));
            if (!battery.isCalibrated()) {
                Serial.println(F("[BATERIA] SEM CALIBRACAO: usando a curva nominal do ADC."));
                Serial.println(F("[BATERIA] Mecca a bateria no multimetro e envie 'vbat <tensao>'."));
            } else {
                Serial.println(F("[BATERIA] Calibragem carregada da NVS."));
            }
        } else {
            Serial.println(F("sem leitura (divisor nao montado?)."));
        }
    } else {
        Serial.println(F("[BATERIA] Monitor desabilitado (PIN_BATTERY_ADC = -1)."));
    }

    // 7. Enlace ESP-NOW: o init e o registro do peer são feitos DEPOIS da
    //    conexão Wi-Fi, porque o peer precisa nascer com o canal atual da
    //    interface (registrá-lo antes usa um canal que o connect sobrescreve).
    espnow.setFilaComandos(&filaComandos);
    g_espnowOk = espnow.begin();
    if (g_espnowOk) {
        espnow.fixChannel();
        espnow.addPeerAfterChannel();
    } else {
        Serial.println(F("[AVISO] ESP-NOW indisponivel. Operando apenas com Wi-Fi."));
    }
}

// =========================================================================
// LOOP NÃO-BLOQUEANTE
// =========================================================================
void loop() {
    uint32_t now = millis();

    // Mede o periodo da iteracao anterior (overflow de millis() e' seguro).
    if (g_loopAnteriorMs != 0) {
        uint32_t periodo = now - g_loopAnteriorMs;
        if (periodo > g_loopMaxMs) g_loopMaxMs = periodo;
    }
    g_loopAnteriorMs = now;
    _controleAtualizouRpm = false;   // o controle deste ciclo ainda não rodou

    uint32_t _tSec;

    // Mantem o Wi-Fi vivo. O g_wifiOk era setado uma unica vez no setup e nunca
    // re-verificado: uma queda de Wi-Fi deixava o dashboard "desconectado" ate
    // um reboot, e o ESP32 nao reconecta de forma confiavel sozinho.
    _tSec = micros();
    if (WiFi.status() != WL_CONNECTED) {
        if (g_wifiOk) {
            g_wifiOk = false;
            Serial.println("[WiFi] Conexao perdida.");
        }
        if (now - g_ultimaTentativaWifi >= 5000) {
            g_ultimaTentativaWifi = now;
            WiFi.reconnect();
            Serial.println("[WiFi] Tentando reconectar...");
        }
    } else if (!g_wifiOk) {
        g_wifiOk = true;
        Serial.print("[WiFi] Reconectado! IP: ");
        Serial.println(WiFi.localIP());
    }

    // Processar eventos Wi-Fi/WebSocket fica a cargo da tarefa de rede
    // (wifi_telemetry.h), para nao bloquear o laço de controle.
    marcarSecao(1, _tSec);   // seção 1: Wi-Fi

    // Alimenta o Watchdog se o sistema estiver operando normalmente
    if (estadoAtual != ESTADO_FALHA_HARDWARE) {
        esp_task_wdt_reset();
    }

    // A telemetria continua ativa em falha de hardware para o dashboard
    // conseguir mostrar o estado, a bateria e o diagnóstico do corte.
    _tSec = micros();
    enviarTelemetria(now);              // so' enfileira; tarefa de rede publica
    marcarSecao(2, _tSec);              // seção 2: telemetria (enfileirada)

    // Gravação e monitoramento de bateria ficam suspensos na falha latched,
    // mas o canal remoto continua disponível para diagnóstico.
    if (estadoAtual != ESTADO_FALHA_HARDWARE) {
        _tSec = micros();
        gravarAmostraRecorder(now);
        marcarSecao(3, _tSec);       // seção 3: gravador em RAM

        _tSec = micros();
        monitorarBateria(now);
        marcarSecao(4, _tSec);       // seção 4: monitor de bateria
    }

    // Comando de dump do gravador via Serial ('d'): dump completo pelo Serial,
    // bloqueante por lotes com cessao (uso com cabo). O dump remoto e' feito
    // sem bloquear: o loop so enfileira linhas para a tarefa de rede.
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'd' || c == 'D') {
            if (dumpOcupado()) {
                Serial.println(F("[REC] Dump remoto em andamento; aguarde terminar."));
            } else {
                _dumpTruncadoAvisado = false;
                recorder.dump();
            }
        }
    }

    processarDumpRemoto(now);
    processarRespostas(now);

    // Tratamento centralizado dos comandos remotos (WebSocket e ESP-NOW).
    // Os dois canais depositam na MESMA fila (fila_comandos.h); o loop e' o
    // unico consumidor. STOP tem flag dedicada, e' consumido antes da fila e
    // limpa o que estava pendente antes dele. Um comando da fila por ciclo.
    String cmdTxt;
    // Parametro do comando (ex.: "vbat 8.22" -> _paramComando = "8.22")
    static char _paramComando[32] = {0};
    bool _comandoVeioPorEspNow = false;
    if (filaComandos.consumirStop()) {
        cmdTxt = "stop";
    } else {
        ComandoRemoto cmd;
        if (filaComandos.desenfileirar(cmd)) {
            Serial.print(F("[LOOP] comando "));
            Serial.print(cmd.canal == CANAL_ESPNOW ? F("ESP-NOW: ") : F("WS: "));
            Serial.println(cmd.tipo);
            _comandoVeioPorEspNow = (cmd.canal == CANAL_ESPNOW);
            switch (cmd.tipo) {
                case 's': cmdTxt = "start"; break;
                case 'x': cmdTxt = "stop";  break;
                case 'p': cmdTxt = "pause"; break;
                case 'r': cmdTxt = "reset"; break;
                case 'd': cmdTxt = "dump";  break;
                case 't': cmdTxt = "reta";  break;   // 't' de "teste de uma reta"
                case 'b': cmdTxt = "retare"; break;  // reta diagnostica em ré
                case 'g': cmdTxt = "pivo";  break;   // 'g' de "giro" (pivo unico)
                case 'q': cmdTxt = "pivo360"; break; // volta unica de 360 graus para diagnostico
                case 'w': cmdTxt = "pivo360r"; break; // volta unica de 360 graus horaria
                case 'm': cmdTxt = "missao_default"; break;
                case 'l': cmdTxt = "missao_limpar"; break;
                case 'a':
                    cmdTxt = "missao_add";
                    strncpy(_paramComando, cmd.param, sizeof(_paramComando) - 1);
                    _paramComando[sizeof(_paramComando) - 1] = '\0';
                    break;
                case 'u': cmdTxt = "missao_run"; break;
                case 'i': cmdTxt = "missao_get"; break;
                case 'v':
                    cmdTxt = "vbat";
                    strncpy(_paramComando, cmd.param, sizeof(_paramComando) - 1);
                    _paramComando[sizeof(_paramComando) - 1] = '\0';
                    break;
                default: break;
            }
        }
    }

    if (!cmdTxt.isEmpty()) {
        const uint8_t canalResp = _comandoVeioPorEspNow ? CANAL_ESPNOW : CANAL_WS;
        if (cmdTxt == "start") {
            if (dumpOcupado()) {
                Serial.println(F("[REC] Dump/consulta em andamento; start recusado."));
            } else if (estadoAtual == ESTADO_AGUARDO_INICIO || estadoAtual == ESTADO_CONCLUIDO) {
                Serial.println("\n>>> COMANDO RECEBIDO! INICIANDO MISSAO ATIVA <<<");
                iniciarMissaoAtiva();
            }
        } else if (cmdTxt == "reta" || cmdTxt == "retare") {
            // Diagnostico: uma unica reta, para no fim. Serve para medir no chao
            // o comprimento real do lado e assim separar "IMU errada" de "PPR errado".
            if (dumpOcupado()) {
                Serial.println(F("[REC] Dump/consulta em andamento; reta recusada."));
            } else if (estadoAtual == ESTADO_AGUARDO_INICIO || estadoAtual == ESTADO_CONCLUIDO) {
                const int8_t sentido = (cmdTxt == "retare") ? -1 : 1;
                Serial.printf("\n>>> MODO RETA UNICA: %.0f mm, sentido %s (diagnostico) <<<\n",
                              MISSAO_QUADRADO_MM, sentido > 0 ? "frente" : "re");
                iniciarDiagnostico(MISSAO_TIPO_RETA, MISSAO_QUADRADO_MM, sentido);
            }
        } else if (cmdTxt == "pivo" || cmdTxt == "pivo360" || cmdTxt == "pivo360r") {
            // Diagnostico: um unico pivo no lugar, para no fim. Serve para medir
            // no chao o angulo real e assim separar "IMU errada" de "bitola errada".
            if (dumpOcupado()) {
                Serial.println(F("[REC] Dump/consulta em andamento; pivo recusado."));
            } else if (estadoAtual == ESTADO_AGUARDO_INICIO || estadoAtual == ESTADO_CONCLUIDO) {
                const float angulo = (cmdTxt == "pivo") ? ANGULO_CURVA_GRAUS : 360.0f;
                const int8_t sentido = (cmdTxt == "pivo360r") ? -1 : 1;
                Serial.printf("\n>>> MODO PIVO UNICO: %.0f graus, sentido %s (diagnostico) <<<\n",
                              angulo, sentido > 0 ? "anti-horario" : "horario");
                iniciarDiagnostico(MISSAO_TIPO_PIVO, angulo, sentido);
            }
        } else if (cmdTxt == "missao_default") {
            missaoDefault(g_missaoRascunho);
            Serial.println(F("[MISSAO] Rascunho restaurado para o quadrado padrao."));
            responderComando("missao_default", true, nullptr, canalResp);
        } else if (cmdTxt == "missao_limpar") {
            missaoLimpar(g_missaoRascunho);
            Serial.println(F("[MISSAO] Rascunho limpo."));
            responderComando("missao_limpar", true, nullptr, canalResp);
        } else if (cmdTxt == "missao_add") {
            const bool ok = missaoAdicionar(g_missaoRascunho, _paramComando);
            if (ok) Serial.printf("[MISSAO] Rascunho: %u segmento(s).\n",
                                  (unsigned)g_missaoRascunho.n);
            else Serial.println(F("[MISSAO] missao_add rejeitado (sintaxe/faixa/limite)."));
            responderComando("missao_add", ok, ok ? nullptr : "invalido", canalResp);
        } else if (cmdTxt == "missao_get") {
            if (dumpOcupado()) {
                responderComando("missao_get", false, "ocupado", canalResp);
            } else {
                _infoAlvo = 0;
                _infoPag = 0;
                _infoCanal = canalResp;
                _infoMissaoPendente = true;
                Serial.println(F("[MISSAO] Enviando ativa e rascunho..."));
            }
        } else if (cmdTxt == "missao_run") {
            if (dumpOcupado()) {
                responderComando("missao_run", false, "ocupado", canalResp);
            } else if (estadoAtual != ESTADO_AGUARDO_INICIO &&
                       estadoAtual != ESTADO_CONCLUIDO) {
                responderComando("missao_run", false, "ocupado", canalResp);
            } else if (!missaoValidar(g_missaoRascunho)) {
                responderComando("missao_run", false, "invalida", canalResp);
                Serial.println(F("[MISSAO] missao_run rejeitado: missao vazia/invalida."));
            } else {
                g_missaoAtiva = g_missaoRascunho;
                Serial.printf("\n>>> MISSAO CARREGADA (%u segmentos) E INICIADA <<<\n",
                              (unsigned)g_missaoAtiva.n);
                iniciarMissaoAtiva();
                responderComando("missao_run", true, nullptr, canalResp);
            }
        } else if (cmdTxt == "vbat") {
            // Calibragem de bateria: "vbat <tensao_real>". A tensao real e' a
            // medida no multimetro nos terminais da bateria. Aplica uma reta de
            // dois pontos: o ponto medido + o vazio (adc 0 -> 0 V).
            float alvo = atof(_paramComando);
            if (alvo > 0.0f && battery.isEnabled()) {
                float adc = battery.lastAdc();
                battery.setCalibracao(adc, alvo, 0.0f, 0.0f);
                battery.salvarCalibracao();   // persiste na NVS (sobrevive ao reboot)
                g_vbat = battery.readVolts();
                Serial.print(F("[BATERIA] Calibrada: adc "));
                Serial.print(adc, 0);
                Serial.print(F(" -> "));
                Serial.print(alvo, 2);
                Serial.print(F(" V | leitura atual: "));
                Serial.print(g_vbat, 2);
                Serial.println(F(" V (gravada na NVS)"));
            } else {
                Serial.println(F("[BATERIA] Calibragem invalida (use 'vbat <tensao>')."));
            }
        } else if (cmdTxt == "dump") {
            if (dumpOcupado()) {
                Serial.println(F("[REC] Ja existe dump em andamento; dump recusado."));
            } else {
                _dumpIdx = 0;
                _dumpTotal = recorder.count();
                _dumpResumoTotal = recorder.resumoCount();
                _dumpFase = 0;
                _dumpAux = 0;
                _dumpTruncadoAvisado = false;
                // Os dois canais dividem o estado do dump; o canal de origem
                // decide para onde as linhas enfileiradas serao enviadas.
                _dumpParaWs = !_comandoVeioPorEspNow;
                _dumpParaEspNow = _comandoVeioPorEspNow;
                Serial.println(_comandoVeioPorEspNow
                    ? F("[REC] Dump remoto via ESP-NOW solicitado.")
                    : F("[REC] Dump remoto via WebSocket solicitado."));
            }
        } else if (cmdTxt == "stop" || cmdTxt == "pause") {
            if (estadoAtual == ESTADO_EXECUTANDO_TRAJETORIA) {
                finalizarRegistroSegundo(1);
                motors.stopAll();
                g_lastPwm1 = ESC_NEUTRO_US;
                g_lastPwm2 = ESC_NEUTRO_US;
                estadoAtual = ESTADO_CONCLUIDO;
                Serial.println("\n[PARADA REMOTA] Trajetoria interrompida!");
            }
        } else if (cmdTxt == "reset") {
            if (dumpOcupado()) {
                Serial.println(F("[REC] Dump/consulta em andamento; reset recusado."));
            } else {
                iniciarMissaoAtiva();
            }
        }
    }

    switch (estadoAtual) {
        case ESTADO_ARMANDO_ESC:
            // Só existe durante o setup(), antes do loop. Se algo o alcançar,
            // trata como aguardo em vez de não fazer nada.
            estadoAtual = ESTADO_AGUARDO_INICIO;
            break;

        case ESTADO_FALHA_HARDWARE:
            motors.stopAll();
            g_lastPwm1 = ESC_NEUTRO_US;
            g_lastPwm2 = ESC_NEUTRO_US;
            delay(500);
            break;

        case ESTADO_EMERGENCIA:
            motors.stopAll();
            g_lastPwm1 = ESC_NEUTRO_US;
            g_lastPwm2 = ESC_NEUTRO_US;
            static uint32_t lastEmergAlert = 0;
            if (now - lastEmergAlert > 2000) {
                lastEmergAlert = now;
                Serial.println("[ALERTA] Robô em ESTADO_EMERGENCIA! Reinicie para operar.");
            }
            delay(50);
            break;

        case ESTADO_AGUARDO_INICIO:
            // Início por Serial (debug). O início remoto via WebSocket é tratado
            // de forma centralizada no topo do loop().
            {
                bool comandoRecebido = false;
                if (Serial.available()) {
                    char c = Serial.read();
                    if (c == 's' || c == 'S' || c == 'g' || c == 'G' || c == '\n') {
                        comandoRecebido = true;
                    }
                }
                if (comandoRecebido) {
                    Serial.println("\n>>> COMANDO RECEBIDO! INICIANDO MISSAO ATIVA <<<");
                    iniciarMissaoAtiva();
                }
            }
            // Timeout automático de 5 segundos (apenas sem Wi-Fi: com Wi-Fi o
            // início é remoto e o buffer do gravador deve ser preservado)
            if (!g_wifiOk && now - g_pausaStartTime >= 5000) {
                Serial.println("\n>>> TIMEOUT DE 5s ATINGIDO! INICIANDO MISSAO ATIVA <<<");
                iniciarMissaoAtiva();
            }
            break;

        case ESTADO_EXECUTANDO_TRAJETORIA:
            // Stop/pause remotos são tratados de forma centralizada no topo do loop().
            _tSec = micros();

            if (subEstado == SUB_INICIAR_SEGMENTO) {
                if (g_segAtual < 1 || g_segAtual > missaoExecucaoN()) {
                    estadoAtual = ESTADO_CONCLUIDO;
                    motors.stopAll();
                    g_lastPwm1 = ESC_NEUTRO_US;
                    g_lastPwm2 = ESC_NEUTRO_US;
                } else {
                    const MissaoSeg seg = missaoExecucaoSeg(g_segAtual);
                    if (seg.tipo == MISSAO_TIPO_RETA) {
                        g_emLinhaReta = true;
                        iniciarMovimentoReta(seg.valor, seg.sentido);
                    } else {
                        g_emLinhaReta = false;
                        float anguloPivo = seg.valor;
#if FECHAR_RUMO_ULTIMO_PIVO
                        // Flag interna so' existe no ultimo pivo do quadrado
                        // padrao; missoes arbitrarias nunca fecham 360 sozinhas.
                        if (!g_execDiagnostico &&
                            (seg.flags & MISSAO_FLAG_FECHAR_360) &&
                            g_segAtual == missaoExecucaoN()) {
                            float yawRealAtual = yawGlobalAtivo() + g_inerciaTotal;
                            anguloPivo = anguloAlvoFechamento(yawRealAtual);
                            Serial.printf("\n[V6-FECHAMENTO] Ultimo pivo: yawReal=%.2f deg -> alvo=%.1f deg\n",
                                          yawRealAtual, anguloPivo);
                        }
#endif
                        iniciarMovimentoCurva(anguloPivo, seg.sentido);
                    }
                    g_lastLoopTime = now;
                }
            }
            else if (subEstado == SUB_EM_MOVIMENTO) {
                if (now - g_lastLoopTime >= CONTROL_LOOP_MS) {
                    processarControleMovimento(now);
                }
            }
            else if (subEstado == SUB_FRENAGEM) {
                // Mantem o pulso de ré por FRENAGEM_TEMPO_MS, integrando a
                // inércia como na pausa (o rumo real precisa incluir o giro
                // durante a frenagem). Depois vai ao neutro e inicia a pausa.
                if (now - g_lastLoopTime >= CONTROL_LOOP_MS) {
                    integrarRumo(now, (now - g_lastLoopTime) / 1000.0f, true);
                }
                if (now - g_frenagemStartTime >= FRENAGEM_TEMPO_MS) {
                    motors.stopAll();
                    g_lastPwm1 = ESC_NEUTRO_US;
                    g_lastPwm2 = ESC_NEUTRO_US;
                    subEstado = SUB_PAUSA_ESTABILIZACAO;
                    g_pausaStartTime = now;
                }
            }
            else if (subEstado == SUB_PAUSA_ESTABILIZACAO) {
                // Integra apenas os acumuladores de INERCIA (nao o rumo global:
                // a IMU deriva quando os motores param e corromperia o mapa).
                if (now - g_lastLoopTime >= CONTROL_LOOP_MS) {
                    integrarRumo(now, (now - g_lastLoopTime) / 1000.0f, true);
                }
                // Aguarda a inércia mecânica estabilizar
                if (now - g_pausaStartTime >= PAUSA_ENTRE_MOVIMENTOS_MS) {
                    finalizarRegistroSegundo(0);
                    if (g_segAtual < missaoExecucaoN()) {
                        g_segAtual++;
                        subEstado = SUB_INICIAR_SEGMENTO;
                    } else {
                        estadoAtual = ESTADO_CONCLUIDO;
                        motors.stopAll();
                        g_lastPwm1 = ESC_NEUTRO_US;
                        g_lastPwm2 = ESC_NEUTRO_US;
                        Serial.println("\n==============================================");
                        Serial.println("  MISSAO CONCLUIDA COM SUCESSO!                ");
                        Serial.println("==============================================\n");
                    }
                }
            }
            marcarSecao(5, _tSec);   // seção 5: controle/FSM (inclui leitura da IMU)
            break;

        case ESTADO_CONCLUIDO:
            motors.stopAll();
            g_lastPwm1 = ESC_NEUTRO_US;
            g_lastPwm2 = ESC_NEUTRO_US;
            static uint32_t lastFinishMsg = 0;
            if (now - lastFinishMsg > 5000) {
                lastFinishMsg = now;
                Serial.println("[STATUS] Execução finalizada com perfeição. Envie 's' ou clique START no dashboard para repetir.");
            }
            {
                bool comandoRecebido = false;
                if (Serial.available()) {
                    char c = Serial.read();
                    if (c == 's' || c == 'S' || c == 'g' || c == 'G') {
                        comandoRecebido = true;
                    }
                }
                if (comandoRecebido) {
                    Serial.println("\n>>> COMANDO RECEBIDO! REINICIANDO MISSAO ATIVA <<<");
                    iniciarMissaoAtiva();
                }
            }
            delay(10);
            break;
    }

    // Fora do SUB_EM_MOVIMENTO o controle não chama updateSpeed(); sem isto o
    // RPM da telemetria ficaria congelado no último valor.
    if (!_controleAtualizouRpm) atualizarRpmForaDeControle(now);
}
