// Testes nativos do gravador de telemetria (telemetry_recorder.h).
//
// Foca no formato do dump e no tratamento de truncamento — a classe de bug que
// ja' corrompeu o CSV remoto sem aviso (revisao de engenharia, itens 2.2/2.3):
// o buffer da linha era 96 bytes, a linha real tem ~98-141, e o snprintf
// truncava a ultima coluna (rpmAlvo).
#include <stdio.h>
#include <string.h>

#include "telemetry_recorder.h"

static int falhas = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FALHA: %s\n", msg); falhas++; } } while (0)

int main() {
    // 1) O cabecalho CSV tem de ter exatamente 17 campos (16 + yaw_real_deg).
    int campos = 1;
    for (const char* p = REC_CSV_HEADER; *p; p++) {
        if (*p == ',') campos++;
    }
    CHECK(campos == 17, "cabecalho deve ter 17 campos");

    // 2) Amostra com os valores mais largos possiveis tem de caber em
    //    DUMP_LINE_MAX. Se um dia a linha passar do buffer, o teste aponta.
    TelemetryRecorder rec;
    rec.begin();
    rec.sample(4294967295u,               // ts com 10 digitos
               REC_EST_EMERGENCIA,         // estado com o maior nome
               4,
               -90.0f,                     // yaw
               3276.0f, -3276.0f,         // yawAbs, yawOdom
               3276.0f,                    // diverg
               327.67f,                    // gyroBias
               3276.7f,                    // yawReal capturado na amostra
               -3276.8f, 3276.8f,          // rpm
               -2147483647, 2147483647, 2147483647,  // ticks
               1150, 1850,                 // pwm
               3276.6f);                   // rpmAlvo

    char linha[DUMP_LINE_MAX];
    size_t n = rec.dumpSample(0, linha, sizeof(linha));
    CHECK(n > 0, "dumpSample nao escreveu nada");
    CHECK(n < sizeof(linha), "linha extrema nao cabe em DUMP_LINE_MAX (truncaria)");

    // 3) A linha tem de fechar com o cabecalho: "REC," + 17 campos.
    int partes = 1;
    for (size_t i = 0; i < n; i++) {
        if (linha[i] == ',') partes++;
    }
    CHECK(partes == 18, "linha deve ter REC + 17 campos");
    CHECK(strstr(linha, ",EMERGENCIA,4") != NULL, "ordenacao das colunas intacta");
    CHECK(strncmp(linha, "REC,", 4) == 0, "linha deve comecar com REC,");
    CHECK(strstr(linha, ",EMERGENCIA,") != NULL, "estado EMERGENCIA deveria aparecer na linha");

    // 4) Com buffer pequeno, o retorno sinaliza truncamento (>= outLen).
    //    Antes o codigo devolvia outLen-1 e o chamador achava que estava bom.
    char pequeno[40];
    size_t t = rec.dumpSample(0, pequeno, sizeof(pequeno));
    CHECK(t >= sizeof(pequeno), "retorno deve sinalizar truncamento quando nao coube");

    // 4b) yawReal permanece associado a cada amostra, mesmo quando uma amostra
    // posterior já tem outra inércia acumulada.
    rec.sample(1000, REC_EST_RETA, 1, 10.0f, 40.0f, 35.0f, 5.0f, 0.0f, 40.0f,
               10.0f, 10.0f, 100, 100, 1000, 1200, 1200, 20.0f);
    rec.sample(1500, REC_EST_PIVO, 1, 90.0f, 85.0f, 80.0f, 5.0f, 0.0f, 90.0f,
               10.0f, 10.0f, 200, 200, 1000, 1200, 1200, 20.0f);
    char linha2[DUMP_LINE_MAX];
    size_t n2 = rec.dumpSample(1, linha2, sizeof(linha2));   // amostra ja gravada
    CHECK(n2 > 0 && n2 < sizeof(linha2), "linha de yawReal nao deve truncar");
    CHECK(strstr(linha2, ",40.00,35.00,5.00,0.000,40.00,10.0,10.0,") != NULL,
          "ordem: yawAbs,yawOdom,diverg,gyroBias,yawReal,rpm1,rpm2");
    char linha3[DUMP_LINE_MAX];
    size_t n3 = rec.dumpSample(2, linha3, sizeof(linha3));
    CHECK(n3 > 0 && strstr(linha3, ",85.00,80.00,5.00,0.000,90.00,10.0,10.0,") != NULL,
          "yawReal posterior deve preservar sua propria inercia capturada");

    // 5) A ultima coluna continua sendo o rpmAlvo (20.0), formatado com 1
    //    casa decimal.
    //    (rpmAlvo e' gravado como RPM*10: 3276.6 RPM vira 32766 e imprime 3276.6)
    char* p = linha + (n - 1);
    while (p > linha && *p != ',') p--;
    double ultimo = strtod(p + 1, NULL);
    CHECK(fabs(ultimo - 3276.6) < 0.05,
          "ultima coluna deveria ser o rpmAlvo (3276.6), veio outro valor");

    // 6) Resumo por segmento (Etapa 3): campos, ordem, publicação e status.
    rec.clear();
    rec.iniciarSegmento(1000, 1, 0);            // lado 1, reta
    CHECK(rec.ultimoResumo() == nullptr, "novo segmento não deve publicar resumo");
    rec.registrarCorte(1500, 100, 120, 45.0f);
    rec.registrarCorte(1600, 999, 999, 999.0f);  // deve ser ignorado
    rec.finalizarSegmento(2000, 100, 120, 45.5f, 7.80f, 0);
    CHECK(rec.resumoCount() == 1, "deve haver 1 resumo");
    const RecSegmento* rs = rec.ultimoResumo();
    CHECK(rs != nullptr, "ultimoResumo deveria existir");
    if (rs) {
        CHECK(rs->tsInicio == 1000 && rs->tsCorte == 1500 && rs->tsEst == 2000,
              "timestamps do resumo");
        CHECK(rs->ticksCorte1 == 100 && rs->ticksCorte2 == 120, "ticks no corte");
        CHECK(rs->ticksEst1 == 100 && rs->ticksEst2 == 120, "ticks estabilizados");
        CHECK(rs->yawCorte_x10 == 450 && rs->yawEst_x10 == 455, "yaw em 0,1°");
        CHECK(rs->inercia_x10 == 5, "inércia em 0,1°");
        CHECK(rs->vbat_x100 == 780, "bateria em 0,01 V");
        CHECK(rs->status == 0, "status concluído");
    }
    char seg[224];
    size_t ns = rec.dumpResumoLinha(0, seg, sizeof(seg));
    CHECK(ns > 0 && ns < sizeof(seg), "linha SEG deve caber no buffer");
    int partesSeg = 1;
    for (size_t i = 0; i < ns; i++) if (seg[i] == ',') partesSeg++;
    CHECK(partesSeg == 16, "linha SEG deve ter SEG + 15 campos");
    CHECK(strstr(seg, "SEG,2000,1,reta,1000,1500,2000,") != NULL,
          "ordem/valor do cabeçalho SEG");
    CHECK(strstr(seg, ",45.00,45.50,0.50,7.80,0") != NULL,
          "valores do resumo (yaw, inércia, vbat, status)");

    // Segmento interrompido e troca de lado/pivô
    rec.iniciarSegmento(3000, 2, 1);
    rec.finalizarSegmento(3100, 200, 220, 90.0f, 7.70f, 1);
    CHECK(rec.resumoCount() == 2, "deve haver 2 resumos");
    CHECK(rec.ultimoResumo() != nullptr, "segundo resumo publicado");
    CHECK(rec.ultimoResumo()->status == 1, "status interrompido");
    CHECK(rec.ultimoResumo()->tipo == 1, "tipo pivô");
    char seg2[224];
    size_t ns2 = rec.dumpResumoLinha(1, seg2, sizeof(seg2));
    CHECK(ns2 > 0 && strstr(seg2, "SEG,3100,2,pivo,3000,3100,3100,") != NULL,
          "resumo de pivô deve usar o tipo correto");

    // Missao de 16 segmentos: o ring precisa guardar todos sem overflow.
    rec.clear();
    for (uint8_t i = 0; i < 16; i++) {
        rec.iniciarSegmento(4000 + i * 10, (uint8_t)(i + 1), (uint8_t)(i % 2));
        rec.registrarCorte(4005 + i * 10, 100 + i, 100 + i, 10.0f);
        rec.finalizarSegmento(4010 + i * 10, 110 + i, 110 + i, 11.0f, 7.80f, 0);
    }
    CHECK(REC_SEG_MAX == 16, "REC_SEG_MAX deve ser 16");
    CHECK(rec.resumoCount() == 16, "16 resumos guardados");
    CHECK(!rec.resumoOverflow(), "sem overflow com 16 segmentos");
    CHECK(rec.dumpResumoLinha(15, seg, sizeof(seg)) > 0 &&
          strstr(seg, "SEG,4160,16,pivo,") != NULL,
          "16o resumo com indice sequencial 16");
    CHECK(rec.dumpResumoLinha(16, seg, sizeof(seg)) == 0,
          "posicao 16 nao existe");

    printf("test_recorder: %d falhas\n", falhas);
    return falhas == 0 ? 0 : 1;
}
