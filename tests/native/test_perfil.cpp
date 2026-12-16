// Testes nativos (sem hardware) do gerador de perfil de velocidade (M1).
//
// Exercita o header real (robo_matematica.h) com os dois modos:
//   PERFIL_TRAPEZIAL == comportamento atual do firmware (regressao)
//   PERFIL_SCURVE    == smoothstep (mesmas rampas)
// Mais uma simulacao de um lado de 500 mm e de um pivô de 90°, com lag de
// primeira ordem no motor e loop de 20 ms, comparando tempo, pico de
// aceleracao e overshoot.
//
// Roda em tests/native/rodar.py (ou direto: g++ -I tests/native -I
// firmware_robo2wd_v4 test_perfil.cpp -o t && ./t).

#include <cstdio>
#include <cmath>
#include <algorithm>

#include "config.h"
#include "robo_matematica.h"

static int _falhas = 0;
static int _testes = 0;

static void verificar(const char* nome, bool cond, const char* detalhe = "") {
    _testes++;
    if (cond) {
        std::printf("  ok   %s\n", nome);
    } else {
        _falhas++;
        std::printf("  FALHA %s  %s\n", nome, detalhe);
    }
}

static bool perto(float a, float b, float tol = 0.01f) {
    return std::fabs(a - b) <= tol;
}

// Comportamento atual (rampa linear), usado como referencia de regressao.
// So' vale para total >= rampaA + rampaD: o firmware antigo nao normaliza
// movimento curto.
static float referenciaLinear(float v0, float v1, float total, float a, float d, float p) {
    if (total <= 0.0f || p <= 0.0f) return v0;
    if (p >= total) return v0;
    float restante = total - p;
    if (p < a) return v0 + (v1 - v0) * (p / a);
    if (restante < d) return v0 + (v1 - v0) * (restante / d);
    return v1;
}

struct Resultado {
    float tempo = 0.0f;
    float sobra = 0.0f;
    float vpico = 0.0f;
    float apico = 0.0f;
    float jerkmax = 0.0f;
    float maxDeltaA = 0.0f;
};

// Simula um movimento. progresso = mm (reta) ou graus (pivo), na mesma
// unidade de total/rampas. v = velocidade das rodas (mm/s), com lag de
// primeira ordem tau. No pivô, omega = 2*v/bitola (rodas opostas).
static Resultado simular(float v0rpm, float v1rpm, float total, float a, float d,
                         PerfilForma forma, float tau, float dt, bool pivô) {
    Resultado r;
    float progresso = 0.0f;
    float v = v0rpm / 60.0f * PI * DIAMETRO_RODA_MM;
    float aAnt = 0.0f;
    int guard = 0;
    int maxPassos = (int)(120.0f / dt);

    while (progresso < total && guard++ < maxPassos) {
        float rpm = calcularRPMPerfil(v0rpm, v1rpm, total, a, d, progresso, forma);
        float alvo = rpm / 60.0f * PI * DIAMETRO_RODA_MM;
        float vn = v + (alvo - v) * (dt / tau);
        float acc = (vn - v) / dt;
        float jerk = (acc - aAnt) / dt;

        r.vpico = std::max(r.vpico, vn);
        r.apico = std::max(r.apico, std::fabs(acc));
        r.jerkmax = std::max(r.jerkmax, std::fabs(jerk));
        r.maxDeltaA = std::max(r.maxDeltaA, std::fabs(acc - aAnt));

        aAnt = acc;
        v = vn;

        if (pivô) {
            progresso += (2.0f * v / DIST_RODAS_MM) * (180.0f / PI) * dt;
        } else {
            progresso += v * dt;
        }
        r.tempo += dt;
    }
    r.sobra = progresso - total;
    return r;
}

int main() {
    const float v0 = 20.0f, v1 = 55.0f, total = 500.0f, a = 50.0f, d = 60.0f;
    const float p0 = 12.0f, p1 = 20.0f, ang = 90.0f, aa = 10.0f, ad = 15.0f;

    std::printf("== gerador de perfil: extremos e regressao ==\n");

    verificar("reta inicio em v0", perto(calcularRPMPerfil(v0, v1, total, a, d, 0.0f, PERFIL_TRAPEZIAL), v0));
    verificar("reta cruzeiro em v1", perto(calcularRPMPerfil(v0, v1, total, a, d, 250.0f, PERFIL_TRAPEZIAL), v1));
    verificar("reta fim em v0", perto(calcularRPMPerfil(v0, v1, total, a, d, total, PERFIL_TRAPEZIAL), v0));
    verificar("pivo inicio em v0", perto(calcularRPMPerfil(p0, p1, ang, aa, ad, 0.0f, PERFIL_TRAPEZIAL), p0));
    verificar("pivo cruzeiro em v1", perto(calcularRPMPerfil(p0, p1, ang, aa, ad, 45.0f, PERFIL_TRAPEZIAL), p1));
    verificar("pivo fim em v0", perto(calcularRPMPerfil(p0, p1, ang, aa, ad, ang, PERFIL_TRAPEZIAL), p0));

    // Regressao: o modo trapezoidal tem de reproduzir a formula antiga.
    bool okRet = true;
    for (float p = 0.0f; p <= total; p += 5.0f) {
        if (!perto(calcularRPMPerfil(v0, v1, total, a, d, p, PERFIL_TRAPEZIAL),
                   referenciaLinear(v0, v1, total, a, d, p), 1e-3f)) { okRet = false; break; }
    }
    verificar("reta trapezoidal == formula atual (500 mm)", okRet);

    bool okPivo = true;
    for (float g = 0.0f; g <= ang; g += 1.0f) {
        if (!perto(calcularRPMPerfil(p0, p1, ang, aa, ad, g, PERFIL_TRAPEZIAL),
                   referenciaLinear(p0, p1, ang, aa, ad, g), 1e-3f)) { okPivo = false; break; }
    }
    verificar("pivo trapezoidal == formula atual (90 deg)", okPivo);

    std::printf("\n== smoothstep: monotonicidade e continuidade ==\n");

    bool monoA = true, monoD = true, dentro = true;
    float ant = -1.0f;
    for (float p = 0.0f; p <= a; p += 0.5f) {
        float rpm = calcularRPMPerfil(v0, v1, total, a, d, p, PERFIL_SCURVE);
        if (rpm <= ant) monoA = false;
        ant = rpm;
    }
    ant = 1000.0f;
    for (float p = total - d; p <= total; p += 0.5f) {
        float rpm = calcularRPMPerfil(v0, v1, total, a, d, p, PERFIL_SCURVE);
        if (rpm >= ant) monoD = false;
        ant = rpm;
    }
    for (float p = 0.0f; p <= total; p += 1.0f) {
        float rpm = calcularRPMPerfil(v0, v1, total, a, d, p, PERFIL_SCURVE);
        if (rpm < v0 - 1e-3f || rpm > v1 + 1e-3f) dentro = false;
    }
    verificar("s-curve monotônico na aceleração", monoA);
    verificar("s-curve monotônico na desaceleração", monoD);
    verificar("s-curve dentro de [v0, v1]", dentro);

    // Na coxinha (fim da rampa de aceleração), a derivada cai para ~0 no S e
    // salta de (v1-v0)/a para 0 no linear.
    float slopeL1 = (calcularRPMPerfil(v0, v1, total, a, d, a - 0.5f, PERFIL_TRAPEZIAL) -
                     calcularRPMPerfil(v0, v1, total, a, d, a - 0.51f, PERFIL_TRAPEZIAL)) / 0.01f;
    float slopeL2 = (calcularRPMPerfil(v0, v1, total, a, d, a + 0.5f, PERFIL_TRAPEZIAL) -
                     calcularRPMPerfil(v0, v1, total, a, d, a + 0.49f, PERFIL_TRAPEZIAL)) / 0.01f;
    float slopeS1 = (calcularRPMPerfil(v0, v1, total, a, d, a - 0.5f, PERFIL_SCURVE) -
                     calcularRPMPerfil(v0, v1, total, a, d, a - 0.51f, PERFIL_SCURVE)) / 0.01f;
    float slopeS2 = (calcularRPMPerfil(v0, v1, total, a, d, a + 0.5f, PERFIL_SCURVE) -
                     calcularRPMPerfil(v0, v1, total, a, d, a + 0.49f, PERFIL_SCURVE)) / 0.01f;
    float jumpL = std::fabs(slopeL1 - slopeL2);
    float jumpS = std::fabs(slopeS1 - slopeS2);
    verificar("linear tem degrau de derivada na coxinha", jumpL > 0.3f,
              "jump esperado ~(v1-v0)/a = 0,7 RPM/mm");
    verificar("s-curve sem degrau de derivada", jumpS < jumpL / 10.0f,
              "smoothstep deve ser C1 na transicao");

    std::printf("\n== movimento curto (normalização das rampas) ==\n");
    const float curto = 40.0f;
    float escala = curto / (a + d);
    float d2 = d * escala;
    verificar("curto: inicio em v0", perto(calcularRPMPerfil(v0, v1, curto, a, d, 0.0f, PERFIL_SCURVE), v0));
    verificar("curto: fim em v0", perto(calcularRPMPerfil(v0, v1, curto, a, d, curto, PERFIL_SCURVE), v0));
    // Esperado manual: smoothstep com as rampas já normalizadas (u=20/d2).
    float u = 20.0f / d2;
    float esperado = v0 + (v1 - v0) * (3.0f*u*u - 2.0f*u*u*u);
    verificar("curto: coincide com rampas normalizadas",
              perto(calcularRPMPerfil(v0, v1, curto, a, d, 20.0f, PERFIL_SCURVE),
                    esperado, 1e-3f),
              "a normalização deve ser independiente das rampas informadas");

    std::printf("\n== simulacao (lag 0,12 s, loop 20 ms) ==\n");
    const float tau = 0.12f, dt = 0.02f;
    Resultado lt = simular(v0, v1, total, a, d, PERFIL_TRAPEZIAL, tau, dt, false);
    Resultado ls = simular(v0, v1, total, a, d, PERFIL_SCURVE, tau, dt, false);
    std::printf("  reta 500 mm:  trapezoidal t=%.2fs sobra=%.1fmm vpico=%.0f apico=%.0f | "
                "S-curve t=%.2fs sobra=%.1fmm vpico=%.0f apico=%.0f\n",
                lt.tempo, lt.sobra, lt.vpico, lt.apico, ls.tempo, ls.sobra, ls.vpico, ls.apico);

    Resultado pt = simular(p0, p1, ang, aa, ad, PERFIL_TRAPEZIAL, tau, dt, true);
    Resultado ps = simular(p0, p1, ang, aa, ad, PERFIL_SCURVE, tau, dt, true);
    std::printf("  pivo 90 deg: trapezoidal t=%.2fs sobra=%.1fdeg vpico=%.0f apico=%.0f | "
                "S-curve t=%.2fs sobra=%.1fdeg vpico=%.0f apico=%.0f\n",
                pt.tempo, pt.sobra, pt.vpico, pt.apico, ps.tempo, ps.sobra, ps.vpico, ps.apico);

    verificar("reta: S-curve nao atrasa o tempo > 5%", ls.tempo <= lt.tempo * 1.05f,
              "tempo deveria ser comparável");
    verificar("reta: pico de aceleração do S dentro de +35%",
              ls.apico <= lt.apico * 1.35f, "esperado +10..25%");
    verificar("reta: overshoot de um passo comparável",
              lt.sobra < 10.0f && ls.sobra < 10.0f, "sobra em mm");
    verificar("pivo: S-curve nao atrasa o tempo > 5%", ps.tempo <= pt.tempo * 1.05f);
    verificar("pivo: pico de aceleração do S dentro de +35%",
              ps.apico <= pt.apico * 1.35f);
    verificar("pivo: overshoot comparável", pt.sobra < 5.0f && ps.sobra < 5.0f,
              "sobra em graus");

    std::printf("\n%d teste(s), %d falha(s)\n", _testes, _falhas);
    return _falhas ? 1 : 0;
}