#ifndef ROBO_MATEMATICA_H
#define ROBO_MATEMATICA_H

// =========================================================================
// Conversoes cinematicas usadas pelo controle de trajetoria.
//
// Extraidas do loop de controle (que ficava embutido em
// iniciarMovimentoReta/iniciarMovimentoCurvo) para poderem ser testadas
// fora do microcontrolador em tests/native — sem mudar o comportamento:
// as formulas sao exatamente as mesmas.
// =========================================================================
#include "config.h"   // MM_POR_PULSO, DIST_RODAS_MM, PI

// Milimetros -> ticks de encoder (truncamento igual ao do firmware).
static inline int32_t ticksParaMm(float mm) {
    return (int32_t)(mm / MM_POR_PULSO);
}

// Angulo de pivô (graus) -> ticks por roda, pelo arco percorrido.
static inline int32_t ticksParaArcoPivo(float anguloGraus) {
    float arco_mm = (PI * DIST_RODAS_MM * (anguloGraus / 360.0f));
    return (int32_t)(arco_mm / MM_POR_PULSO);
}

// Rotacao do chassis (graus) a partir de um par de deltas de ticks COM SINAL.
// Tracao diferencial: omega = (v1 - v2)/L. Sentido: dTicks1 > dTicks2 gira
// anti-horario (mesma convencao do yaw do BMI160, eixo Z para cima).
static inline float ticksDeltaParaGraus(int32_t dTicks1, int32_t dTicks2) {
    return (float)(dTicks1 - dTicks2) * MM_POR_PULSO / DIST_RODAS_MM * (180.0f / PI);
}

// ────────────────────────────────────────────────────────────────────────────
// ============================================================================
// Perfis de velocidade (M1: gerador testavel nativamente).
//
// v0/v1 em RPM; total em mm (reta) ou graus (pivo); rampas nas mesmas
// unidades. A forma da rampa e' escolhida por PerfilForma:
//   PERFIL_TRAPEZIAL: rampa linear (comportamento atual do firmware)
//   PERFIL_SCURVE: smoothstep (3u^2 - 2u^3), sem degraus nas bordas
// Movimentos menores que a soma das rampas normalizam as rampas na mesma
// proporcao (o firmware antigo nao fazia isso e nao desacelerava).
// ============================================================================
enum PerfilForma {
    PERFIL_TRAPEZIAL = 0,
    PERFIL_SCURVE = 1
};

// Forma da rampa em u (0..1). Linear para o baseline; smoothstep para o S.
static inline float formaRampa(float u, PerfilForma forma) {
    if (forma == PERFIL_SCURVE) {
        if (u <= 0.0f) return 0.0f;
        if (u >= 1.0f) return 1.0f;
        return 3.0f * u * u - 2.0f * u * u * u;
    }
    return u;
}

// RPM alvo em function do progresso. v0/v1 em RPM, total/rampas em mm ou
// graus. No fim da desaceleracao o valor volta para v0 (o robo para).
static inline float calcularRPMPerfil(float v0, float v1, float total,
                                      float rampaA, float rampaD,
                                      float progresso, PerfilForma forma) {
    if (total <= 0.0f) return v0;
    if (progresso <= 0.0f) return v0;
    if (progresso >= total) return v0;

    float a = (rampaA > 0.0f) ? rampaA : 0.0f;
    float d = (rampaD > 0.0f) ? rampaD : 0.0f;
    if (a + d <= 0.0f) return v1;
    if (a + d > total) {   // movimento curto: estira as rampas para caber
        float escala = total / (a + d);
        a *= escala;
        d *= escala;
    }

    float restante = total - progresso;
    float u;
    if (progresso < a) {
        u = progresso / a;
    } else if (restante < d) {
        u = restante / d;
    } else {
        return v1;
    }

    float rpm = v0 + (v1 - v0) * formaRampa(u, forma);
    float minimo = (v0 < v1) ? v0 : v1;
    float maximo = (v0 < v1) ? v1 : v0;
    if (rpm < minimo) rpm = minimo;
    if (rpm > maximo) rpm = maximo;
    return rpm;
}

// Criterios de parada dos segmentos.
//
// Extraidos de processarControleMovimento() para serem testaveis fora do
// microcontrolador (tests/native/test_pivo.cpp) — as expressoes sao
// exatamente as mesmas.
// ────────────────────────────────────────────────────────────────────────────

// Reta: a distancia medida pelos encoders e o criterio primario.
static inline bool atingiuMetaReta(int32_t avgTicks, int32_t targetTicks) {
    return avgTicks >= targetTicks;
}

// Pivo: com IMU ativa ela e a autoridade do angulo, mas a odometria precisa
// confirmar movimento (guarda MIN_TICKS_PIVO) e serve de rede de seguranca
// (fallback PIVO_FALLBACK_FATOR) caso a IMU falhe. Sem IMU, para por ticks.
static inline bool atingiuMetaPivo(int32_t avgTicks, float yawAbs,
                                   int32_t targetTicks, float anguloTotalGraus,
                                   bool imuAtiva) {
    if (!imuAtiva) return avgTicks >= targetTicks;
    bool movimentoConfirmado = (avgTicks >= MIN_TICKS_PIVO);
    return movimentoConfirmado &&
           ((yawAbs >= (anguloTotalGraus - PIVO_ANTECIPACAO_GRAUS)) ||
            (avgTicks >= (int32_t)(targetTicks * PIVO_FALLBACK_FATOR)));
}

#endif
