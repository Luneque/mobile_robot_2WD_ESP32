#include <cmath>
#include <cstdio>

#include "robo_matematica.h"

static int g_ok = 0;
static int g_falha = 0;

static void check(bool cond, const char* nome) {
    if (cond) {
        g_ok++;
        printf("  ok   %s\n", nome);
    } else {
        g_falha++;
        printf("  FAIL %s\n", nome);
    }
}

static bool perto(float a, float b, float tol = 1e-3f) {
    return std::fabs(a - b) <= tol;
}

int main() {
    printf("== fusao sensorial (filtro complementar 1D) ==\n");

    // 1. Peso adaptativo
    check(perto(pesoOdomAdaptativo(true), 0.03f), "peso padrao em reta = 0.03");
    check(perto(pesoOdomAdaptativo(false), 0.0f), "peso padrao em pivo = 0.00");

    // 2. Limitacao (clamp) do peso
    check(perto(atualizarYawComplementar(10.0f, 1.0f, 5.0f, -0.5f), 11.0f),
          "peso negativo saturado em 0 (usa apenas IMU)");
    check(perto(atualizarYawComplementar(10.0f, 1.0f, 5.0f, 1.5f), 15.0f),
          "peso > 1 saturado em 1 (usa apenas odometria)");

    // 3. Combinacao linear basica
    check(perto(atualizarYawComplementar(0.0f, 1.0f, 0.0f, 0.1f), 0.9f),
          "combinacao 90% IMU / 10% odom");

    // 4. Em pivo (peso 0), segue exatamente a IMU sem sofrer erro de derrapagem
    float yawPivo = 0.0f;
    float p = pesoOdomAdaptativo(false);
    yawPivo = atualizarYawComplementar(yawPivo, 90.44f, 89.56f, p);
    check(perto(yawPivo, 90.44f), "pivo preserva leitura da IMU");

    // 5. Em reta com drift artificial na IMU, reduz o erro acumulado
    float yawImu = 0.0f;
    float yawFund = 0.0f;
    float pr = pesoOdomAdaptativo(true);
    for (int i = 0; i < 100; ++i) {
        float dImu = 0.05f;   // drift artificial de +5 deg no total
        float dOdom = 0.0f;   // robo andando reto
        yawImu += dImu;
        yawFund = atualizarYawComplementar(yawFund, dImu, dOdom, pr);
    }
    check(yawFund < yawImu, "reta com drift: yaw fundido deriva menos que IMU pura");
    check(perto(yawFund, 5.0f * (1.0f - pr), 1e-2f),
          "reta com drift: reducao proporcional ao peso da odometria");

    // 6. Fixture real do quadrado de 28/12/2026 (rodada 2: yawReal = 359.96)
    struct Seg { bool reta; float dImu; float dOdom; };
    const Seg quadrado[] = {
        {true,  -0.37f, -1.43f},
        {false, 90.44f, 89.56f},
        {true,  -0.53f, -1.28f},
        {false, 91.40f, 88.25f},
        {true,  -0.67f, -1.45f},
        {false, 90.85f, 89.85f},
        {true,  -1.78f, -1.45f},
        {false, 90.63f, 86.75f},
    };
    float yImuQ = 0.0f, yFundQ = 0.0f;
    for (const auto& s : quadrado) {
        yImuQ += s.dImu;
        yFundQ = atualizarYawComplementar(yFundQ, s.dImu, s.dOdom,
                                          pesoOdomAdaptativo(s.reta));
    }
    check(perto(yImuQ, 359.97f, 0.05f), "fixture quadrado: soma IMU = 359.97 deg");
    check(std::fabs(yFundQ - yImuQ) < 0.2f,
          "fixture quadrado: fusao mantem fechamento proximo de 360 deg");

    // 7. Compensacao dinamica de tensao (calcularFatorVbat)
    check(perto(calcularFatorVbat(0.0f), 1.0f), "vbat invalida -> fator 1.0");
    check(perto(calcularFatorVbat(7.50f), 1.0f), "vbat nominal 7.50V -> fator 1.0");
    check(perto(calcularFatorVbat(8.00f), 7.50f / 8.00f, 1e-3f),
          "vbat 8.00V reduz feedforward (~0.9375)");
    check(perto(calcularFatorVbat(7.20f), 7.50f / 7.20f, 1e-3f),
          "vbat 7.20V aumenta feedforward (~1.0417)");
    check(perto(calcularFatorVbat(12.0f), VBAT_FATOR_MIN),
          "vbat alta saturada em VBAT_FATOR_MIN");
    check(perto(calcularFatorVbat(5.0f), VBAT_FATOR_MAX),
          "vbat baixa saturada em VBAT_FATOR_MAX");

    printf("\n%d testes, %d falhas\n", g_ok + g_falha, g_falha);
    return g_falha ? 1 : 0;
}
