// Testes nativos das missoes parametrizaveis (missao.h, item 5 / V6).
#include <stdio.h>
#include <string.h>

#include "missao.h"

static int falhas = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FALHA: %s\n", msg); falhas++; } } while (0)

int main() {
    // 1) Default = 8 segmentos (4 x reta 500 + pivo 90), fechando 360 no ultimo.
    Missao m;
    missaoDefault(m);
    CHECK(m.n == 8, "default tem 8 segmentos");
    CHECK(missaoValidar(m), "default e' valida");
    for (int i = 0; i < 8; i++) {
        const MissaoSeg& s = m.seg[i];
        CHECK(s.tipo == (i % 2 == 0 ? MISSAO_TIPO_RETA : MISSAO_TIPO_PIVO),
              "alternancia reta/pivo");
        CHECK(s.valor == (i % 2 == 0 ? 500.0f : 90.0f), "valor default");
        CHECK(s.sentido == 1, "sentido default anti-horario");
        CHECK(s.flags == ((i == 7) ? MISSAO_FLAG_FECHAR_360 : 0),
              "flag de fechamento so no ultimo pivo");
    }

    // 2) Missao vazia e' invalida; limpar + adicionar funciona.
    Missao r;
    missaoLimpar(r);
    CHECK(!missaoValidar(r), "missao vazia invalida");
    CHECK(!missaoAdicionar(r, ""), "parametro vazio rejeitado");
    CHECK(missaoAdicionar(r, "r 500"), "adiciona reta 500");
    CHECK(r.n == 1 && r.seg[0].tipo == MISSAO_TIPO_RETA &&
          r.seg[0].valor == 500.0f && r.seg[0].sentido == 1,
          "reta 500 sentido default +1");
    CHECK(missaoAdicionar(r, "p 90 -1"), "adiciona pivo horario");
    CHECK(r.n == 2 && r.seg[1].tipo == MISSAO_TIPO_PIVO &&
          r.seg[1].valor == 90.0f && r.seg[1].sentido == -1,
          "pivo 90 sentido -1");
    CHECK(missaoValidar(r), "missao montada e' valida");

    // 3) Faixas e sintaxe.
    Missao x;
    missaoLimpar(x);
    CHECK(!missaoAdicionar(x, "r 49"), "reta < 50 mm rejeitada");
    CHECK(!missaoAdicionar(x, "r 2001"), "reta > 2000 mm rejeitada");
    CHECK(!missaoAdicionar(x, "p 0"), "pivo 0 rejeitado");
    CHECK(!missaoAdicionar(x, "p 361"), "pivo > 360 rejeitado");
    CHECK(!missaoAdicionar(x, "r -500"), "valor negativo rejeitado (sinal vai no sentido)");
    CHECK(!missaoAdicionar(x, "r 500 2"), "sentido diferente de +-1 rejeitado");
    CHECK(!missaoAdicionar(x, "r 500 +1 extra"), "token extra rejeitado");
    CHECK(!missaoAdicionar(x, "x 500"), "tipo invalido rejeitado");
    CHECK(!missaoAdicionar(x, "r abc"), "valor nao numerico rejeitado");
    CHECK(x.n == 0, "rejeicoes nao alteram a missao");

    // 4) Limites de 1 e 16 segmentos; 17o e' recusado sem alterar.
    Missao a;
    missaoLimpar(a);
    CHECK(missaoAdicionar(a, "p 90"), "primeiro segmento aceito");
    for (int i = 1; i < MISSAO_MAX_SEG; i++) {
        CHECK(missaoAdicionar(a, "r 100"), "adiciona ate 16");
    }
    CHECK(a.n == MISSAO_MAX_SEG && missaoValidar(a), "missao de 16 segmentos valida");
    Missao antes = a;
    CHECK(!missaoAdicionar(a, "r 100"), "17o segmento recusado");
    CHECK(missaoIgual(a, antes), "recusa do 17o nao altera a missao");

    // 5) Segmentos consecutivos da mesma natureza e inicio por pivo.
    Missao c;
    missaoLimpar(c);
    CHECK(missaoAdicionar(c, "p 90"), "inicia por pivo");
    CHECK(missaoAdicionar(c, "p 90"), "dois pivos seguidos");
    CHECK(missaoAdicionar(c, "r 500"), "reta depois de pivos");
    CHECK(missaoAdicionar(c, "r 500"), "duas retas seguidas");
    CHECK(missaoAdicionar(c, "p 45 -1"), "pivo horario no fim");
    CHECK(missaoValidar(c), "sequencia arbitraria valida");

    // 6) Flag FECHAR_360 so' e' aceita no ultimo pivo.
    Missao f;
    missaoLimpar(f);
    f.n = 2;
    f.seg[0] = {90.0f, MISSAO_TIPO_PIVO, 1, MISSAO_FLAG_FECHAR_360};
    f.seg[1] = {90.0f, MISSAO_TIPO_PIVO, 1, 0};
    CHECK(!missaoValidar(f), "flag no pivo intermediario rejeitada");
    f.seg[0].flags = 0;
    f.seg[1].flags = MISSAO_FLAG_FECHAR_360;
    CHECK(missaoValidar(f), "flag no ultimo pivo aceita");
    f.seg[1].tipo = MISSAO_TIPO_RETA;
    f.seg[1].valor = 500.0f;
    CHECK(!missaoValidar(f), "flag em reta rejeitada");

    // 7) Serializacao round-trip preserva n, tipos, valores, sentidos e flags.
    char buf[320];
    size_t k = missaoSerializar(c, buf, sizeof(buf));
    CHECK(k > 0 && k < sizeof(buf), "serializacao cabe no buffer");
    Missao d;
    CHECK(missaoDesserializar(buf, d), "desserializacao aceita");
    CHECK(missaoIgual(c, d), "round-trip preserva a missao");
    k = missaoSerializar(m, buf, sizeof(buf));
    CHECK(k > 0 && missaoDesserializar(buf, d) && missaoIgual(m, d),
          "round-trip preserva flag FECHAR_360");
    CHECK(!missaoDesserializar("", d), "texto vazio rejeitado");
    CHECK(!missaoDesserializar("17;r,500.000,1,0", d), "n > 16 rejeitado");

    printf("test_missao: %d falhas\n", falhas);
    return falhas == 0 ? 0 : 1;
}
