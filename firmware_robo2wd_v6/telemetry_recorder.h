/**
 * telemetry_recorder.h — Gravador de telemetria em RAM com replay (V6)
 *
 * Motivação: no teste com o robô no solo não há como manter o cabo serial
 * conectado. Este módulo grava amostras em RAM durante a execução e as
 * despeja via serial (CSV) quando solicitado, permitindo registrar o teste
 * completo e analisá-lo depois.
 *
 * Uso:
 *   TelemetryRecorder rec;
 *   rec.begin();                          // no setup()
 *   rec.sample(now, estado, lado, ...);   // no loop, a cada REC_INTERVAL_MS
 *   rec.dump();                           // despeja o buffer via Serial, em lotes
 *
 * Comandos que disparam o dump:
 *   - Serial: caractere 'd'
 *   - WebSocket: "dump"
 *
 * Formato do dump (uma linha por amostra, 17 campos):
 *   REC,<ts>,<estado>,<lado>,<yaw>,<yawAbs>,<yawOdom>,<diverg>,<gyroBias>,
 *   <yawReal>,<rpm1>,<rpm2>,<ticks1>,<ticks2>,<ticksAlvo>,<pwm1>,<pwm2>,<rpmAlvo>
 * yawReal e' capturado junto da amostra (yawAbs + inerciaTotal naquele instante).
 */

#ifndef TELEMETRY_RECORDER_H
#define TELEMETRY_RECORDER_H

#include <Arduino.h>
#include "config.h"

// ─────────────────────────────────────────────────────────────────────────────
// Configuração do gravador
// ─────────────────────────────────────────────────────────────────────────────
#ifndef REC_INTERVAL_MS
#define REC_INTERVAL_MS     50      // 20 Hz de gravação
#endif
#ifndef REC_MAX_SAMPLES
// 1640 amostras a 20 Hz = 82 s de teste. A V6 reserva mais DRAM estatica
// (missoes e ring de 16 resumos); estas 20 amostras (20 x 44 B = 880 B)
// mantem a .dram0.bss dentro do limite com margem.
#define REC_MAX_SAMPLES     1640
#endif

// Tamanho do buffer de UMA linha de dump. A linha tem 17 colunas: medido com
// os especificadores reais da serializacao, ~98 bytes no caso tipico e ate
// ~141 no pior caso. O limite anterior (96 no .ino) truncava a ultima coluna
// (rpmAlvo) sem nenhum aviso.
#ifndef DUMP_LINE_MAX
#define DUMP_LINE_MAX        160
#endif
// Quantas linhas do dump por Serial entre uma cessao e outra. Despejar 1700
// linhas (~150 KB a 115200 baud, ~13 s) de uma vez seguraria o loop() por mais
// tempo que o Task Watchdog de 5 s, que reiniciaria o robo no meio do dump.
#ifndef REC_DUMP_YIELD_A_CADA
#define REC_DUMP_YIELD_A_CADA 10
#endif

// Cabeçalho CSV do dump (compatível com o logger WebSocket)
static const char REC_CSV_HEADER[] __attribute__((used)) =
    "timestamp_ms,estado,lado,yaw_deg,yaw_abs_deg,yaw_odom_deg,diverg_deg,gyro_bias_dps,"
    "yaw_real_deg,rpm_esq,rpm_dir,ticks_esq,ticks_dir,ticks_alvo,pwm_esq_us,pwm_dir_us,rpm_alvo";

// ─────────────────────────────────────────────────────────────────────────────
// Amostra gravada (44 bytes com alinhamento do ESP32)
// ─────────────────────────────────────────────────────────────────────────────
struct RecSample {
    uint32_t ts;        // millis() desde o boot
    uint8_t  estado;    // código de estado (ver REC_EST_*)
    uint8_t  lado;      // indice sequencial do segmento (1–16)
    int16_t  yaw;       // graus * 100 (precisão de 0,01°, relativo ao segmento)
    int16_t  yawAbs;    // graus * 10 (rumo global integrado, anti-horario = positivo)
    int16_t  yawOdom;   // graus * 10 (rumo global por odometria dos encoders)
    int16_t  diverg;    // graus * 10 (yawAbs - yawOdom)
    int16_t  gyroBias;  // graus/s * 100 (bias residual medido no boot)
    int16_t  yawReal;   // graus * 10 (yawAbs + inercia acumulada na amostra)
    int16_t  rpm1;      // RPM * 10
    int16_t  rpm2;      // RPM * 10
    int32_t  ticks1;
    int32_t  ticks2;
    int32_t  ticksAlvo;
    uint16_t pwm1;      // µs
    uint16_t pwm2;      // µs
    int16_t  rpmAlvo;   // RPM * 10
};

// Códigos de estado (compatíveis com o texto da telemetria)
enum RecEstado {
    REC_EST_FALHA = 0,
    REC_EST_ARMANDO,
    REC_EST_AGUARDO,
    REC_EST_RETA,
    REC_EST_PIVO,
    REC_EST_PAUSA,
    REC_EST_CONCLUIDO,
    REC_EST_EMERGENCIA
};

// ─────────────────────────────────────────────────────────────────────────────
// Resumo por segmento (Etapa 3 do plano)
//
// O gravador de amostras (REC) registra a série a 20 Hz. Para calibração,
// cada segmento também precisa do ponto exato do corte (antes da inércia),
// dos ticks depois da estabilização e do tempo/ângulo/bateria do trecho.
// Esses valores são gravados em uma segunda tabela, impressa no dump depois
// das amostras e serializada em linhas "SEG,..." para o replay e para o
// logger remoto. O formato é estável e tem sua própria coluna de cabeçalho;
// as linhas REC não mudam, então dumps antigos continuam válidos.
// ─────────────────────────────────────────────────────────────────────────────
#ifndef REC_SEG_MAX
#define REC_SEG_MAX 16       // ate 16 segmentos por missao (o buffer e' limpo no reancorar)
#endif

struct RecSegmento {
    uint32_t tsInicio;       // início do movimento
    uint32_t tsCorte;        // instante do corte (antes da inércia)
    uint32_t tsEst;          // instante da estabilização (fim)
    uint8_t  lado;           // indice sequencial do segmento (1–16)
    uint8_t  tipo;           // 0 = reta, 1 = pivô
    uint8_t  status;         // 0 = concluído, 1 = interrompido
    uint8_t  corteRegistrado;
    int32_t  ticksCorte1;    // ticks no corte (roda esquerda)
    int32_t  ticksCorte2;    // ticks no corte (roda direita)
    int32_t  ticksEst1;      // ticks estabilizados (roda esquerda)
    int32_t  ticksEst2;      // ticks estabilizados (roda direita)
    int16_t  yawCorte_x10;   // graus * 10 no corte
    int16_t  yawEst_x10;     // graus * 10 após a estabilização
    int16_t  inercia_x10;    // graus * 10 (yawEst - yawCorte)
    int16_t  vbat_x100;      // volts * 100 (-100 = desabilitado)
};

static const char REC_SEG_CSV_HEADER[] __attribute__((used)) =
    "ts_ms,lado,tipo,ts_inicio_ms,ts_corte_ms,ts_est_ms,"
    "ticks_corte_esq,ticks_corte_dir,ticks_est_esq,ticks_est_dir,"
    "yaw_corte_deg,yaw_est_deg,inercia_deg,vbat_v,status";

static inline const char* recEstadoTxt(uint8_t e) {
    switch (e) {
        case REC_EST_FALHA:     return "FALHA";
        case REC_EST_ARMANDO:   return "ARMANDO";
        case REC_EST_AGUARDO:   return "AGUARDO";
        case REC_EST_RETA:      return "RETA";
        case REC_EST_PIVO:      return "PIVO";
        case REC_EST_PAUSA:     return "PAUSA";
        case REC_EST_CONCLUIDO: return "CONCLUIDO";
        case REC_EST_EMERGENCIA:return "EMERGENCIA";
        default:                return "AGUARDO";
    }
}

// Formata um resumo de segmento em uma linha "SEG,..." (SEG + 15 campos).
// Usado pelo dump serial e pelo envio remoto; a ordem tem de bater com
// REC_SEG_CSV_HEADER.
static size_t formatarResumo(const RecSegmento& s, char* out, size_t outLen) {
    if (outLen < 2) return 0;
    int k = snprintf(out, outLen,
        "SEG,%lu,%u,%s,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%.2f,%.2f,%.2f,%.2f,%u",
        (unsigned long)s.tsEst, (unsigned)s.lado, (s.tipo == 0) ? "reta" : "pivo",
        (unsigned long)s.tsInicio, (unsigned long)s.tsCorte, (unsigned long)s.tsEst,
        (long)s.ticksCorte1, (long)s.ticksCorte2,
        (long)s.ticksEst1, (long)s.ticksEst2,
        s.yawCorte_x10 / 10.0f, s.yawEst_x10 / 10.0f, s.inercia_x10 / 10.0f,
        s.vbat_x100 / 100.0f, (unsigned)s.status);
    if (k < 0) return 0;
    return (size_t)k;   // k >= outLen => truncado
}

// ─────────────────────────────────────────────────────────────────────────────
// Classe gravadora
// ─────────────────────────────────────────────────────────────────────────────
class TelemetryRecorder {
public:
    void begin() {
        _count = 0;
        _head = 0;
        _overflow = false;
        _lastSample = 0;
        _recording = true;
    }

    // Grava uma amostra se o intervalo mínimo já passou.
    void sample(uint32_t now, uint8_t estado, uint8_t lado,
                float yaw, float yawAbs, float yawOdom, float diverg, float gyroBias,
                float yawReal,
                float rpm1, float rpm2,
                int32_t ticks1, int32_t ticks2, int32_t ticksAlvo,
                uint32_t pwm1, uint32_t pwm2, float rpmAlvo) {
        if (!_recording) return;
        if (now - _lastSample < REC_INTERVAL_MS) return;
        _lastSample = now;

        RecSample& s = _buf[_head];
        s.ts        = now;
        s.estado    = estado;
        s.lado      = lado;
        s.yaw       = (int16_t)lroundf(yaw * 100.0f);
        s.yawAbs    = (int16_t)lroundf(yawAbs * 10.0f);
        s.yawOdom   = (int16_t)lroundf(yawOdom * 10.0f);
        s.diverg    = (int16_t)lroundf(diverg * 10.0f);
        s.gyroBias  = (int16_t)lroundf(gyroBias * 100.0f);
        s.yawReal   = (int16_t)lroundf(yawReal * 10.0f);
        s.rpm1      = (int16_t)lroundf(rpm1 * 10.0f);
        s.rpm2      = (int16_t)lroundf(rpm2 * 10.0f);
        s.ticks1    = ticks1;
        s.ticks2    = ticks2;
        s.ticksAlvo = ticksAlvo;
        s.pwm1      = (uint16_t)pwm1;
        s.pwm2      = (uint16_t)pwm2;
        s.rpmAlvo   = (int16_t)lroundf(rpmAlvo * 10.0f);

        _head++;
        if (_head >= REC_MAX_SAMPLES) {
            _head = 0;
            _overflow = true;
        }
        if (_count < REC_MAX_SAMPLES) _count++;
    }

    // Limpa o buffer (usado ao reiniciar a trajetória)
    void clear() {
        _count = 0;
        _head = 0;
        _overflow = false;
        _lastSample = 0;
        _segAtivo = false;
        _segCount = 0;
        _segHead = 0;
        _segOverflow = false;
        _segAtivo = false;
        _resumoPublicado = false;
        memset(&_segPend, 0, sizeof(_segPend));
    }

    // Inicia o resumo de um segmento. Chamado no início de cada reta/pivô.
    void iniciarSegmento(uint32_t now, uint8_t lado, uint8_t tipo) {
        _segPend = RecSegmento{};
        _segPend.tsInicio = now;
        _segPend.lado = lado;
        _segPend.tipo = tipo;
        _segPend.status = 1;   // provisório; finalizarSegmento() substitui
        _segPend.corteRegistrado = false;
        _segPend.vbat_x100 = -100;
        _segAtivo = true;
        _resumoPublicado = false;
    }

    // Registra o instante e os ticks exatos do corte, antes da inércia.
    void registrarCorte(uint32_t now, int32_t ticks1, int32_t ticks2, float yawReal) {
        if (!_segAtivo || _segPend.corteRegistrado) return;
        _segPend.tsCorte = now;
        _segPend.ticksCorte1 = ticks1;
        _segPend.ticksCorte2 = ticks2;
        _segPend.yawCorte_x10 = (int16_t)lroundf(yawReal * 10.0f);
        _segPend.corteRegistrado = true;
    }

    // Fecha o resumo com os ticks estabilizados, o rumo real final, a bateria
    // e o status (0 = concluído, 1 = interrompido).
    void finalizarSegmento(uint32_t now, int32_t ticks1, int32_t ticks2,
                           float yawReal, float vbat, uint8_t status) {
        if (!_segAtivo) return;
        if (!_segPend.corteRegistrado) {
            // Parada antecipada sem corte registrado: usa o instante atual
            // como corte, para o resumo não ficar incompleto.
            _segPend.tsCorte = now;
            _segPend.ticksCorte1 = ticks1;
            _segPend.ticksCorte2 = ticks2;
            _segPend.yawCorte_x10 = (int16_t)lroundf(yawReal * 10.0f);
            _segPend.corteRegistrado = true;
        }
        _segPend.tsEst = now;
        _segPend.ticksEst1 = ticks1;
        _segPend.ticksEst2 = ticks2;
        _segPend.yawEst_x10 = (int16_t)lroundf(yawReal * 10.0f);
        _segPend.inercia_x10 = (int16_t)lroundf((yawReal - _segPend.yawCorte_x10 / 10.0f) * 10.0f);
        _segPend.vbat_x100 = (int16_t)lroundf(vbat * 100.0f);
        _segPend.status = status;
        _resumoPublicado = true;

        _seg[_segHead] = _segPend;
        _segHead = (uint8_t)((_segHead + 1) % REC_SEG_MAX);
        if (_segCount < REC_SEG_MAX) _segCount++;
        else _segOverflow = true;
        _segAtivo = false;
    }

    uint16_t resumoCount() const { return _segCount; }
    bool     resumoOverflow() const { return _segOverflow; }

    // Último resumo finalizado, ou nullptr se ainda não foi publicado.
    // Usado pela telemetria remota; o dump continua enviando todo o ring.
    const RecSegmento* ultimoResumo() const {
        if (!_resumoPublicado || _segCount == 0) return nullptr;
        uint8_t idx = (uint8_t)((_segHead - 1 + REC_SEG_MAX) % REC_SEG_MAX);
        return &_seg[idx];
    }

    // Serializa uma linha "SEG,..." no buffer fornecido. Retorna o tamanho;
    // >= outLen indica truncamento. Retorna 0 se a posição não existir.
    size_t dumpResumoLinha(uint16_t pos, char* out, size_t outLen) {
        if (outLen < 2 || pos >= _segCount) return 0;
        uint16_t idx;
        if (_segOverflow) idx = (uint16_t)((_segHead + pos) % REC_SEG_MAX);
        else idx = pos;
        return formatarResumo(_seg[idx], out, outLen);
    }

    // Funcao de cessao chamada entre lotes do dump por Serial. O chamador

    // Reinicia a gravação a partir de "agora" (evita gravar a pausa pós-teste)
    void restart(uint32_t now) {
        _count = 0;
        _head = 0;
        _overflow = false;
        _lastSample = now;
    }

    // Funcao de cessao chamada entre lotes do dump por Serial. O chamador
    // registra com setYieldFn() algo que alimente o Task Watchdog e ceda o
    // processador — sem isso um dump completo reiniciaria o robo.
    typedef void (*YieldFn)();
    void setYieldFn(YieldFn fn) { _yieldFn = fn; }

    // Despeja o buffer via Serial em CSV, uma amostra por linha, em lotes.
    uint16_t dump() {
        uint16_t n = _count;
        Serial.println(F("\n[REC] Iniciando dump do gravador de telemetria..."));
        Serial.print(F("[REC] Amostras: "));
        Serial.print(n);
        if (_overflow) Serial.print(F(" (buffer circular: descartou as mais antigas)"));
        Serial.println();
        Serial.println(REC_CSV_HEADER);

        uint16_t start = _overflow ? _head : 0;
        for (uint16_t i = 0; i < n; i++) {
            uint16_t idx = (uint16_t)((start + i) % REC_MAX_SAMPLES);
            const RecSample& s = _buf[idx];
            Serial.print(F("REC,"));
            Serial.print(s.ts);        Serial.print(',');
            Serial.print(recEstadoTxt(s.estado)); Serial.print(',');
            Serial.print(s.lado);      Serial.print(',');
            Serial.print(s.yaw / 100.0f, 2);  Serial.print(',');
            Serial.print(s.yawAbs / 10.0f, 1); Serial.print(',');
            Serial.print(s.yawOdom / 10.0f, 1); Serial.print(',');
            Serial.print(s.diverg / 10.0f, 1); Serial.print(',');
            Serial.print(s.gyroBias / 100.0f, 2); Serial.print(',');
            Serial.print(s.yawReal / 10.0f, 1); Serial.print(',');
            Serial.print(s.rpm1 / 10.0f, 1);  Serial.print(',');
            Serial.print(s.rpm2 / 10.0f, 1);  Serial.print(',');
            Serial.print(s.ticks1);    Serial.print(',');
            Serial.print(s.ticks2);    Serial.print(',');
            Serial.print(s.ticksAlvo); Serial.print(',');
            Serial.print(s.pwm1);      Serial.print(',');
            Serial.print(s.pwm2);      Serial.print(',');
            Serial.println(s.rpmAlvo / 10.0f, 1);
            if (_yieldFn && ((i + 1) % REC_DUMP_YIELD_A_CADA == 0)) _yieldFn();
        }
        if (_segCount > 0) {
            Serial.println();
            Serial.println(F("[SEG] Resumos de segmento (Etapa 3)"));
            Serial.println(REC_SEG_CSV_HEADER);
            uint16_t n = _segCount;
            for (uint16_t i = 0; i < n; i++) {
                uint16_t idx = (_segOverflow ? (uint16_t)((_segHead + i) % REC_SEG_MAX) : i);
                char linha[224];
                size_t k = formatarResumo(_seg[idx], linha, sizeof(linha));
                if (k) Serial.println(linha);
            }
        }
        Serial.println(F("[REC] Dump concluido."));
        return n;
    }

    // Serializa uma amostra em CSV dentro do buffer fornecido (para envio via WS/ESP-NOW).
    // Retorna o tamanho da linha. Se o valor for >= outLen, a linha foi TRUNCADA:
    // assim o chamador distingue um dump valido de um cortado.
    size_t dumpSample(uint16_t pos, char* out, size_t outLen) {
        if (outLen < 2) return 0;
        uint16_t idx;
        if (_overflow) {
            idx = (uint16_t)((_head + pos) % REC_MAX_SAMPLES);
        } else {
            idx = pos;
        }
        const RecSample& s = _buf[idx];
        // ATENCAO: 16 conversoes para 16 argumentos, nesta ordem — ts, estado,
        // lado, yaw, yawAbs, yawOdom, diverg, gyroBias, rpm1, rpm2, ticks1,
        // ticks2, ticksAlvo, pwm1, pwm2, rpmAlvo. Ja' houve aqui um %.2f a
        // mais (17 conversoes x 16 args): comportamento indefinido no snprintf
        // e a linha remota saia com um campo espuria.
        // yawReal foi capturado junto da amostra. Nao consultar a inercia global
        // aqui: o dump pode acontecer muito depois do movimento.
        // Formato: 18 campos (REC,ts,estado,lado,yaw,yawAbs,yawOdom,diverg,gyroBias,yawReal,rpm1,rpm2,ticks1,ticks2,ticksAlvo,pwm1,pwm2,rpmAlvo).
        int k = snprintf(out, outLen,
            "REC,%lu,%s,%u,%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%.1f,%.1f,%ld,%ld,%ld,%u,%u,%.1f",
            (unsigned long)s.ts, recEstadoTxt(s.estado), (unsigned)s.lado,
            s.yaw / 100.0f, s.yawAbs / 10.0f, s.yawOdom / 10.0f, s.diverg / 10.0f,
            s.gyroBias / 100.0f, s.yawReal / 10.0f, s.rpm1 / 10.0f, s.rpm2 / 10.0f,
            (long)s.ticks1, (long)s.ticks2, (long)s.ticksAlvo,
            (unsigned)s.pwm1, (unsigned)s.pwm2, s.rpmAlvo / 10.0f);
        if (k < 0) return 0;
        return (size_t)k;   // k >= outLen => linha truncada
    }

    uint16_t count() const { return _count; }
    bool     overflow() const { return _overflow; }
    void     setRecording(bool on) { _recording = on; }

private:
    RecSample _buf[REC_MAX_SAMPLES];
    uint16_t  _head = 0;
    uint16_t  _count = 0;
    bool      _overflow = false;
    uint32_t  _lastSample = 0;
    bool      _recording = true;
    YieldFn   _yieldFn = nullptr;

    // Resumos por segmento (Etapa 3)
    RecSegmento _segPend;
    RecSegmento _seg[REC_SEG_MAX];
    uint8_t     _segHead = 0;
    uint8_t     _segCount = 0;
    bool        _segOverflow = false;
    bool        _segAtivo = false;
    bool        _resumoPublicado = false;

};

#endif // TELEMETRY_RECORDER_H
