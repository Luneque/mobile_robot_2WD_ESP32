#ifndef MISSAO_H
#define MISSAO_H

// =========================================================================
// Missoes parametrizaveis (item 5 do plano de medio prazo, Versao 6).
//
// Uma missao e' uma lista ordenada de 1 a 16 segmentos atomicos do tipo
// RETA (mm) ou PIVO (graus). O quadrado padrao e' representado por 8
// segmentos e o ultimo pivo carrega a flag interna FECHAR_360, que preserva
// o fechamento em 360 graus validado na V5. Missoes arbitrarias nunca
// fecham 360 automaticamente.
//
// C++ puro, sem dependencia de Arduino, para ser testado em tests/native.
// =========================================================================

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MISSAO_MAX_SEG          16
#define MISSAO_TIPO_RETA        0
#define MISSAO_TIPO_PIVO        1
#define MISSAO_FLAG_FECHAR_360  0x01

#define MISSAO_RETA_MIN_MM      50.0f
#define MISSAO_RETA_MAX_MM      2000.0f
#define MISSAO_PIVO_MIN_DEG     1.0f
#define MISSAO_PIVO_MAX_DEG     360.0f

// Tamanho do quadrado padrao (mm por lado / graus por pivo).
#ifndef MISSAO_QUADRADO_MM
#define MISSAO_QUADRADO_MM      500.0f
#endif
#ifndef MISSAO_QUADRADO_GRAUS
#define MISSAO_QUADRADO_GRAUS   90.0f
#endif

// Ordem dos campos escolhida para ocupar 8 bytes no ESP32 (float primeiro,
// depois os tres bytes de metadados); a DRAM do firmware opera no limite.
struct MissaoSeg {
    float   valor;     // mm (reta) ou graus (pivo), sempre positivo
    uint8_t tipo;      // MISSAO_TIPO_RETA ou MISSAO_TIPO_PIVO
    int8_t  sentido;   // +1 ou -1
    uint8_t flags;     // MISSAO_FLAG_FECHAR_360 (interno)
};

struct Missao {
    uint8_t   n;
    uint8_t   flags;
    MissaoSeg seg[MISSAO_MAX_SEG];
};

static inline bool missaoTipoValido(uint8_t tipo) {
    return tipo == MISSAO_TIPO_RETA || tipo == MISSAO_TIPO_PIVO;
}

static inline void missaoLimpar(Missao& m) {
    memset(&m, 0, sizeof(m));
}

// Quadrado padrao: 4 x (reta 500 mm + pivo 90 graus anti-horario). O ultimo
// pivo tem a flag de fechamento em 360 graus (comportamento da V5).
static inline void missaoDefault(Missao& m) {
    missaoLimpar(m);
    for (uint8_t i = 0; i < 4; i++) {
        MissaoSeg& r = m.seg[m.n++];
        r.tipo = MISSAO_TIPO_RETA;
        r.valor = MISSAO_QUADRADO_MM;
        r.sentido = 1;
        r.flags = 0;

        MissaoSeg& p = m.seg[m.n++];
        p.tipo = MISSAO_TIPO_PIVO;
        p.valor = MISSAO_QUADRADO_GRAUS;
        p.sentido = 1;
        p.flags = (i == 3) ? MISSAO_FLAG_FECHAR_360 : 0;
    }
    m.flags = 0;
}

static inline bool missaoIgual(const Missao& a, const Missao& b) {
    if (a.n != b.n || a.flags != b.flags) return false;
    for (uint8_t i = 0; i < a.n; i++) {
        const MissaoSeg& x = a.seg[i];
        const MissaoSeg& y = b.seg[i];
        if (x.tipo != y.tipo || x.sentido != y.sentido ||
            x.flags != y.flags || fabsf(x.valor - y.valor) > 0.0005f) {
            return false;
        }
    }
    return true;
}

// Valida a missao inteira. A flag FECHAR_360 so' e' aceita no ultimo
// segmento, e apenas se ele for um pivo.
static inline bool missaoValidar(const Missao& m) {
    if (m.n < 1 || m.n > MISSAO_MAX_SEG) return false;
    for (uint8_t i = 0; i < m.n; i++) {
        const MissaoSeg& s = m.seg[i];
        if (!missaoTipoValido(s.tipo)) return false;
        if (!isfinite(s.valor)) return false;
        if (s.sentido != 1 && s.sentido != -1) return false;
        if (s.flags & ~MISSAO_FLAG_FECHAR_360) return false;
        if (s.tipo == MISSAO_TIPO_RETA) {
            if (s.valor < MISSAO_RETA_MIN_MM || s.valor > MISSAO_RETA_MAX_MM) return false;
            if (s.flags != 0) return false;
        } else {
            if (s.valor < MISSAO_PIVO_MIN_DEG || s.valor > MISSAO_PIVO_MAX_DEG) return false;
            if ((s.flags & MISSAO_FLAG_FECHAR_360) && i != m.n - 1) return false;
        }
    }
    return true;
}

// Parser de um token numerico estrito (sem lixo no fim).
static inline bool missaoLerFloat(const char* tok, float& out) {
    if (!tok || !tok[0]) return false;
    char* fim = nullptr;
    float v = strtof(tok, &fim);
    if (fim == tok || *fim != '\0' || !isfinite(v)) return false;
    out = v;
    return true;
}

static inline bool missaoLerInt(const char* tok, long& out) {
    if (!tok || !tok[0]) return false;
    char* fim = nullptr;
    long v = strtol(tok, &fim, 10);
    if (fim == tok || *fim != '\0') return false;
    out = v;
    return true;
}

// Adiciona um segmento ao final da missao a partir do parametro textual:
//   "r 500"       -> reta 500 mm sentido +1
//   "r 500 -1"    -> reta 500 mm sentido -1
//   "p 90 +1"     -> pivo 90 graus anti-horario
// Retorna false (sem alterar a missao) se a sintaxe, a faixa ou o limite
// de segmentos forem invalidos.
static inline bool missaoAdicionar(Missao& m, const char* param) {
    if (m.n >= MISSAO_MAX_SEG || !param) return false;

    char buf[32];
    size_t len = strlen(param);
    if (len >= sizeof(buf)) return false;
    memcpy(buf, param, len + 1);

    char* tok[4] = {nullptr, nullptr, nullptr, nullptr};
    int nt = 0;
    char* p = buf;
    while (*p) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;
        if (nt >= 4) return false;
        tok[nt++] = p;
        while (*p && *p != ' ' && *p != '\t') p++;
        if (*p) *p++ = '\0';
    }
    if (nt < 2 || nt > 3) return false;

    uint8_t tipo;
    if (tok[0][0] == 'r' || tok[0][0] == 'R') tipo = MISSAO_TIPO_RETA;
    else if (tok[0][0] == 'p' || tok[0][0] == 'P') tipo = MISSAO_TIPO_PIVO;
    else return false;
    if (tok[0][1] != '\0') return false;

    float valor = 0.0f;
    if (!missaoLerFloat(tok[1], valor)) return false;

    long sentido = 1;
    if (nt == 3 && !missaoLerInt(tok[2], sentido)) return false;
    if (sentido != 1 && sentido != -1) return false;

    // Valor e' sempre positivo; o sinal fica no sentido.
    if (valor <= 0.0f) return false;

    Missao candidata = m;
    MissaoSeg& s = candidata.seg[candidata.n];
    s.tipo = tipo;
    s.valor = valor;
    s.sentido = (int8_t)sentido;
    s.flags = 0;
    candidata.n++;
    if (!missaoValidar(candidata)) return false;
    m = candidata;
    return true;
}

// Formato compacto para troca/diagnostico:
//   "<n>;<tipo>,<valor>,<sentido>,<flags>;..."
// Retorna o tamanho escrito; >= outLen indica truncamento.
static inline size_t missaoSerializar(const Missao& m, char* out, size_t outLen) {
    if (!out || outLen < 2) return 0;
    int k = snprintf(out, outLen, "%u", (unsigned)m.n);
    if (k < 0 || (size_t)k >= outLen) return (size_t)k;
    size_t pos = (size_t)k;
    for (uint8_t i = 0; i < m.n; i++) {
        const MissaoSeg& s = m.seg[i];
        if (pos + 1 >= outLen) return outLen;
        out[pos++] = ';';
        int w = snprintf(out + pos, outLen - pos, "%u,%.3f,%d,%u",
                         (unsigned)s.tipo, s.valor, (int)s.sentido, (unsigned)s.flags);
        if (w < 0) return 0;
        if ((size_t)w >= outLen - pos) return outLen;
        pos += (size_t)w;
    }
    return pos;
}

// Reconstroi uma missao do formato acima. Retorna false se invalida.
static inline bool missaoDesserializar(const char* texto, Missao& out) {
    if (!texto) return false;
    Missao m;
    missaoLimpar(m);

    char buf[320];
    size_t len = strlen(texto);
    if (len == 0 || len >= sizeof(buf)) return false;
    memcpy(buf, texto, len + 1);

    char* p = buf;
    char* fim = strchr(p, ';');
    if (fim) *fim++ = '\0';
    long n = 0;
    if (!missaoLerInt(p, n) || n < 1 || n > MISSAO_MAX_SEG) return false;

    for (long i = 0; i < n; i++) {
        if (!fim) return false;
        char* item = fim;
        char* sep = strchr(item, ';');
        if (sep) *sep++ = '\0';
        fim = sep;
        if (strlen(item) == 0) return false;

        char* c1 = strchr(item, ',');
        if (!c1) return false;
        *c1++ = '\0';
        char* c2 = strchr(c1, ',');
        if (!c2) return false;
        *c2++ = '\0';
        char* c3 = strchr(c2, ',');
        if (!c3) return false;
        *c3++ = '\0';
        if (strchr(c3, ',')) return false;

        long tipo = 0, sentido = 0, flags = 0;
        float valor = 0.0f;
        if (!missaoLerInt(item, tipo) || !missaoLerFloat(c1, valor) ||
            !missaoLerInt(c2, sentido) || !missaoLerInt(c3, flags)) return false;
        if (tipo < 0 || tipo > 255 || sentido < -128 || sentido > 127 ||
            flags < 0 || flags > 255) return false;

        MissaoSeg& s = m.seg[m.n++];
        s.tipo = (uint8_t)tipo;
        s.valor = valor;
        s.sentido = (int8_t)sentido;
        s.flags = (uint8_t)flags;
    }
    if (fim && *fim != '\0') return false;
    if (m.n != (uint8_t)n || !missaoValidar(m)) return false;
    out = m;
    return true;
}

#endif // MISSAO_H
