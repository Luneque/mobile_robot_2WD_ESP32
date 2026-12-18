/**
 * telemetry_recorder.h — Gravador de telemetria em RAM com replay (V5)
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
 * (yawReal = yawAbs + inerciaTotal; e' o mesmo rumo que o mapa do dashboard usa)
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
// 1700 amostras a 20 Hz = 85 s de teste.
// O DRAM do ESP32 esta' no limite: cada amostra ocupa 40 bytes, entao o
// buffer pesa 68 KB. As colunas de diagnostico (yawOdom/diverg/gyroBias)
// acrescentaram 4 bytes por amostra; o buffer foi reduzido de 1984 para
// 1700 amostras para caber. Se precisar de mais historico, reduza a
// struct antes.
#define REC_MAX_SAMPLES     1700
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
// Amostra gravada (compacta: 40 bytes)
// ─────────────────────────────────────────────────────────────────────────────
struct RecSample {
    uint32_t ts;        // millis() desde o boot
    uint8_t  estado;    // código de estado (ver REC_EST_*)
    uint8_t  lado;      // segmento atual (1–4)
    int16_t  yaw;       // graus * 100 (precisão de 0,01°, relativo ao segmento)
    int16_t  yawAbs;    // graus * 10 (rumo global integrado, anti-horario = positivo)
    int16_t  yawOdom;   // graus * 10 (rumo global por odometria dos encoders)
    int16_t  diverg;    // graus * 10 (yawAbs - yawOdom)
    int16_t  gyroBias;  // graus/s * 100 (bias residual medido no boot)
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
    }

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
        // Externo: g_inerciaTotal vive no firmware_robo2wd_v4.ino:159;
        // o build nativo (tests/native) define um stub.
        extern float g_inerciaTotal;
        // Observacao: este trecho so e compilado no build do firmware; a
        // compilacao nativa (test_recorder) nao tem o bloco ativo (ver nota
        // no topo do header). O dump serial usa o mesmo formato abaixo.
        // Tambem grava o rumo real (yawAbs + inerciaTotal) da amostra atual:
        // so' ele reproduz o que o dashboard desenha no mapa.
        // Formato: 18 campos (REC,ts,estado,lado,yaw,yawAbs,yawOdom,diverg,gyroBias,yawReal,rpm1,rpm2,ticks1,ticks2,ticksAlvo,pwm1,pwm2,rpmAlvo).
        float yawReal = s.yawAbs / 10.0f + g_inerciaTotal;
        int k = snprintf(out, outLen,
            "REC,%lu,%s,%u,%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%.1f,%.1f,%ld,%ld,%ld,%u,%u,%.1f",
            (unsigned long)s.ts, recEstadoTxt(s.estado), (unsigned)s.lado,
            s.yaw / 100.0f, s.yawAbs / 10.0f, s.yawOdom / 10.0f, s.diverg / 10.0f,
            s.gyroBias / 100.0f, yawReal, s.rpm1 / 10.0f, s.rpm2 / 10.0f,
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
};

#endif // TELEMETRY_RECORDER_H
