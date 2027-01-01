// Testes nativos da fila de comandos remotos (fila_comandos.h, item 9).
//
// Garante o que o slot unico antigo (_newCommand/_lastCmd) nao cumpria:
// comandos em rajada nao se sobrescrevem, o parametro viaja junto, o canal
// de origem e' preservado e STOP nunca e' descartado por fila cheia.
#include <stdio.h>
#include <string.h>
#include <string>

#include "fila_comandos.h"

static int falhas = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FALHA: %s\n", msg); falhas++; } } while (0)

static ComandoRemoto cmd(char tipo, uint8_t canal = CANAL_WS, const char* p = "") {
    ComandoRemoto c{};
    c.tipo = tipo;
    c.canal = canal;
    strncpy(c.param, p, sizeof(c.param) - 1);
    return c;
}

int main() {
    // 1) Parser: nomes longos, atalhos, parametro e comando desconhecido.
    ComandoRemoto c;
    CHECK(comandoDeTexto("start", CANAL_WS, c) && c.tipo == 's' && c.param[0] == '\0',
          "start -> 's'");
    CHECK(comandoDeTexto("  stop\r\n", CANAL_ESPNOW, c) && c.tipo == 'x' &&
          c.canal == CANAL_ESPNOW, "stop com espacos/quebras -> 'x' no canal ESP-NOW");
    CHECK(comandoDeTexto("vbat 8.22", CANAL_WS, c) && c.tipo == 'v' &&
          strcmp(c.param, "8.22") == 0, "vbat preserva o parametro");
    CHECK(comandoDeTexto("v 7.95  ", CANAL_WS, c) && c.tipo == 'v' &&
          strcmp(c.param, "7.95") == 0, "atalho v e trim a direita");
    CHECK(comandoDeTexto("pivo360r", CANAL_WS, c) && c.tipo == 'w', "pivo360r -> 'w'");
    CHECK(comandoDeTexto("missao_default", CANAL_WS, c) && c.tipo == 'm', "missao_default -> 'm'");
    CHECK(comandoDeTexto("missao_limpar", CANAL_WS, c) && c.tipo == 'l', "missao_limpar -> 'l'");
    CHECK(comandoDeTexto("missao_add r 500 1", CANAL_WS, c) && c.tipo == 'a' &&
          strcmp(c.param, "r 500 1") == 0, "missao_add preserva o parametro");
    CHECK(comandoDeTexto("missao_run", CANAL_WS, c) && c.tipo == 'u', "missao_run -> 'u'");
    CHECK(comandoDeTexto("missao_get", CANAL_ESPNOW, c) && c.tipo == 'i' &&
          c.canal == CANAL_ESPNOW, "missao_get -> 'i' no canal ESP-NOW");
    CHECK(!comandoDeTexto("comando_inexistente", CANAL_WS, c),
          "comando desconhecido deve ser rejeitado");
    CHECK(!comandoDeTexto("", CANAL_WS, c), "mensagem vazia deve ser rejeitada");

    // 2) Fila FIFO: dois comandos rapidos nao se sobrescrevem (o bug antigo).
    FilaComandos f;
    CHECK(f.registrar(cmd('s')), "enfileira start");
    CHECK(f.registrar(cmd('p')), "enfileira pause");
    CHECK(f.registrar(cmd('v', CANAL_WS, "8.22")), "enfileira vbat");
    CHECK(f.tamanho() == 3, "3 comandos na fila");
    ComandoRemoto out;
    CHECK(f.desenfileirar(out) && out.tipo == 's', "primeiro e' start");
    CHECK(f.desenfileirar(out) && out.tipo == 'p', "segundo e' pause");
    CHECK(f.desenfileirar(out) && out.tipo == 'v' && strcmp(out.param, "8.22") == 0,
          "terceiro e' vbat 8.22");
    CHECK(!f.desenfileirar(out), "fila vazia depois de consumir tudo");

    // 3) Canal de origem preservado (dump responde pelo canal que pediu).
    f.registrar(cmd('d', CANAL_ESPNOW));
    CHECK(f.desenfileirar(out) && out.tipo == 'd' && out.canal == CANAL_ESPNOW,
          "canal ESP-NOW preservado");

    // 4) Overflow: fila cheia recusa o excedente e conta o descarte.
    f.limpar();
    for (int i = 0; i < CMD_FILA_MAX; i++) {
        ComandoRemoto x = cmd('r');
        x.param[0] = (char)('0' + (i % 10));
        x.param[1] = '\0';
        CHECK(f.registrar(x), "enfileira dentro da capacidade");
    }
    CHECK(!f.registrar(cmd('t')), "fila cheia recusa o excedente");
    CHECK(f.descartados() == 1, "descarte contabilizado");
    CHECK(f.desenfileirar(out) && out.tipo == 'r' && out.param[0] == '0',
          "overflow nao altera o primeiro item");
    CHECK(f.tamanho() == CMD_FILA_MAX - 1, "tamanho cai apos consumo");

    // 5) STOP tem prioridade: nao entra na fila, e' consumido uma vez e limpa
    //    comandos anteriores (start pendente nao pode rodar depois do stop).
    f.limpar();
    f.registrar(cmd('s'));
    f.registrar(cmd('r'));
    CHECK(f.registrar(cmd('x')), "stop sempre aceito");
    CHECK(f.stopPendente(), "flag de stop ligada");
    CHECK(f.tamanho() == 0, "stop limpa os comandos anteriores");
    f.registrar(cmd('p'));   // chegou DEPOIS do stop: deve sobreviver
    CHECK(f.consumirStop(), "primeiro consumo ve o stop");
    CHECK(!f.consumirStop(), "stop e' consumido uma unica vez");
    CHECK(f.desenfileirar(out) && out.tipo == 'p',
          "comando posterior ao stop permanece na fila");

    // 6) STOP com fila cheia: nunca depende de espaco na fila.
    f.limpar();
    for (int i = 0; i < CMD_FILA_MAX; i++) f.registrar(cmd('r'));
    CHECK(!f.enfileirar(cmd('t')), "fila cheia");
    CHECK(f.registrar(cmd('x')), "stop com fila cheia e' aceito");
    CHECK(f.stopPendente() && f.tamanho() == 0, "stop limpa a fila cheia");

    // 7) Parametro longo e' truncado com terminador, sem estourar o buffer.
    f.limpar();
    char longo[80];
    memset(longo, '9', sizeof(longo) - 1);
    longo[sizeof(longo) - 1] = '\0';
    ComandoRemoto g = cmd('v');
    CHECK(comandoDeTexto((char*)("vbat " + std::string(longo)).c_str(), CANAL_WS, g),
          "parser aceita parametro longo");
    CHECK(strlen(g.param) == CMD_PARAM_MAX - 1 && g.param[CMD_PARAM_MAX - 1] == '\0',
          "parametro truncado no maximo e terminado");

    // 8) Capacidade comporta limpar + 16 missao_add + run em rajada.
    CHECK(CMD_FILA_MAX >= 18, "fila comporta missao completa em rajada");
    f.limpar();
    for (int i = 0; i < 18; i++) {
        ComandoRemoto x = cmd(i == 0 ? 'l' : (i == 17 ? 'u' : 'a'),
                              CANAL_WS, "r 500 1");
        CHECK(f.registrar(x), "enfileira missao em rajada");
    }
    CHECK(f.tamanho() == 18, "18 comandos de missao na fila");

    printf("test_fila_comandos: %d falhas\n", falhas);
    return falhas == 0 ? 0 : 1;
}
