#ifndef FILA_COMANDOS_H
#define FILA_COMANDOS_H

// =========================================================================
// Fila de comandos remotos (item 9 do plano de medio prazo).
//
// Antes o WebSocket e o ESP-NOW gravavam o comando em um slot unico
// (_newCommand / _lastCmd): dois comandos rapidos se sobrescreviam e o
// dispatch podia ler o caractere errado entre hasNewCommand() e
// getLastCommand(). Aqui os callbacks (tarefa de rede e callback do ESP-NOW)
// depositam em uma fila circular e o loop consome em ordem.
//
// STOP e' tratado fora da fila, em uma flag dedicada: nunca e' descartado
// por fila cheia e e' consumido antes dos demais comandos.
//
// O parser de texto e o anel sao C++ puro (testados em tests/native); a
// secao critica so existe no ESP32.
// =========================================================================

#include <stdint.h>
#include <string.h>

#ifndef CMD_FILA_MAX
// 18 = limpar + 16 missao_add + run em rajada sem descartar segmentos.
#define CMD_FILA_MAX      18
#endif
#ifndef CMD_PARAM_MAX
// 24 B como o antigo _lastParam[24]; cobre "vbat 8.22" e comandos curtos de
// missao/calibracao. A fila e' estatica (item 9): cada byte conta na DRAM.
#define CMD_PARAM_MAX     20
#endif

// Canal de origem do comando (usado para o dump responder pelo canal certo).
#define CANAL_WS          0
#define CANAL_ESPNOW      1

struct ComandoRemoto {
    char    tipo;                  // 's','x','p','r','d','t','b','g','q','w','v','m','l','a','u','i'
    uint8_t canal;                 // CANAL_WS ou CANAL_ESPNOW
    char    param[CMD_PARAM_MAX];  // parametro opcional (ex.: "vbat 8.22" -> "8.22")
};

// Texto do comando -> codigo curto. Aceita nome longo e atalho de 1 letra
// (os mesmos que o handler WebSocket ja aceitava). Retorna '\0' se desconhecido.
static inline char codigoComandoTexto(const char* tok) {
    if (!tok || !tok[0]) return '\0';
    if (strcmp(tok, "start") == 0 || strcmp(tok, "s") == 0) return 's';
    if (strcmp(tok, "stop") == 0) return 'x';
    if (strcmp(tok, "pause") == 0 || strcmp(tok, "p") == 0) return 'p';
    if (strcmp(tok, "reset") == 0 || strcmp(tok, "r") == 0) return 'r';
    if (strcmp(tok, "dump") == 0 || strcmp(tok, "d") == 0) return 'd';
    if (strcmp(tok, "reta") == 0 || strcmp(tok, "t") == 0) return 't';
    if (strcmp(tok, "retare") == 0 || strcmp(tok, "b") == 0) return 'b';
    if (strcmp(tok, "pivo") == 0 || strcmp(tok, "g") == 0) return 'g';
    if (strcmp(tok, "pivo360") == 0 || strcmp(tok, "q") == 0) return 'q';
    if (strcmp(tok, "pivo360r") == 0 || strcmp(tok, "w") == 0) return 'w';
    if (strcmp(tok, "vbat") == 0 || strcmp(tok, "v") == 0) return 'v';
    if (strcmp(tok, "missao_default") == 0) return 'm';
    if (strcmp(tok, "missao_limpar") == 0) return 'l';
    if (strcmp(tok, "missao_add") == 0) return 'a';
    if (strcmp(tok, "missao_run") == 0) return 'u';
    if (strcmp(tok, "missao_get") == 0) return 'i';
    return '\0';
}

// Converte a mensagem de texto recebida ("start", "vbat 8.22", ...) em um
// ComandoRemoto. Retorna false se vazia ou desconhecida.
static inline bool comandoDeTexto(const char* msg, uint8_t canal, ComandoRemoto& out) {
    out.tipo = '\0';
    out.canal = canal;
    out.param[0] = '\0';
    if (!msg) return false;

    const char* p = msg;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (!*p) return false;

    char tok[16];
    size_t n = 0;
    while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
        if (n + 1 < sizeof(tok)) tok[n++] = *p;
        p++;
    }
    tok[n] = '\0';

    char cod = codigoComandoTexto(tok);
    if (cod == '\0') return false;
    out.tipo = cod;

    while (*p == ' ' || *p == '\t') p++;
    size_t k = 0;
    while (*p && *p != '\r' && *p != '\n') {
        if (k + 1 < CMD_PARAM_MAX) out.param[k++] = *p;
        p++;
    }
    // Remove espacos a direita do parametro.
    while (k > 0 && (out.param[k - 1] == ' ' || out.param[k - 1] == '\t')) k--;
    out.param[k] = '\0';
    return true;
}

class FilaComandos {
public:
    // Deposita um comando ja parseado: STOP vai para a flag dedicada; os
    // demais entram na fila (se houver espaco).
    bool registrar(const ComandoRemoto& c) {
        if (c.tipo == '\0') return false;
        if (c.tipo == 'x') {
            sinalizarStop();
            return true;
        }
        return enfileirar(c);
    }

    bool enfileirar(const ComandoRemoto& c) {
        entra();
        bool ok = false;
        if (_n < CMD_FILA_MAX) {
            _itens[_tail] = c;
            _tail = (uint8_t)((_tail + 1) % CMD_FILA_MAX);
            _n++;
            ok = true;
        } else {
            _descartados++;
        }
        sai();
        return ok;
    }

    bool desenfileirar(ComandoRemoto& out) {
        entra();
        bool ok = false;
        if (_n > 0) {
            out = _itens[_head];
            _head = (uint8_t)((_head + 1) % CMD_FILA_MAX);
            _n--;
            ok = true;
        }
        sai();
        return ok;
    }

    uint8_t tamanho() const {
        entra();
        uint8_t n = _n;
        sai();
        return n;
    }

    uint32_t descartados() const {
        entra();
        uint32_t d = _descartados;
        sai();
        return d;
    }

    void limpar() {
        entra();
        _head = _tail = _n = 0;
        _descartados = 0;
        _stop = false;
        sai();
    }

    // STOP tem prioridade e tambem descarta o que estava na fila antes dele:
    // se um 'start' chegou e logo depois um 'stop', o start pendente nao pode
    // ser executado depois da parada. Comandos recebidos DEPOIS do stop
    // entram normalmente na fila e sao processados apos o stop ser consumido.
    void sinalizarStop() {
        entra();
        _stop = true;
        _head = _tail = _n = 0;
        sai();
    }

    // Consome a flag de STOP (retorna true uma unica vez por STOP recebido).
    bool consumirStop() {
        entra();
        bool s = _stop;
        _stop = false;
        sai();
        return s;
    }

    bool stopPendente() const { return _stop; }

private:
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
    // produtores: tarefa de rede (WS) e callback do ESP-NOW; consumidor: loop.
    mutable portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
    void entra() const { portENTER_CRITICAL(&_mux); }
    void sai() const { portEXIT_CRITICAL(&_mux); }
#else
    void entra() const {}
    void sai() const {}
#endif

    ComandoRemoto _itens[CMD_FILA_MAX];
    uint8_t  _head = 0;
    uint8_t  _tail = 0;
    uint8_t  _n = 0;
    uint32_t _descartados = 0;
    volatile bool _stop = false;
};

#endif // FILA_COMANDOS_H
