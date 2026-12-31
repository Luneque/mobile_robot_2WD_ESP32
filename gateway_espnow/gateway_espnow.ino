// =========================================================================
// GATEWAY ESP-NOW — ESP32 (placa auxiliar)
// Ponte bidirecional: ESP-NOW (robô) <-> Serial USB (PC)
// =========================================================================
// INSTRUÇÕES DE USO:
// 1. Grave este firmware em um ESP32 auxiliar via Arduino IDE.
//    Placa: "ESP32 Dev Module".
//    O gateway VALIDADO foi um ESP-WROOM-32 classico (fqbn esp32:esp32:esp32).
//    O ESP32-S3 era o plano original, mas a placa apresentou defeito e nao
//    chegou a ser usado. O codigo e' de placa generica e roda em qualquer
//    ESP32 (classico, S3, C3...).
//    Selecione a porta USB correta.
// 2. Após a gravação, abra o Monitor Serial (115200 baud) e anote o MAC
//    impresso na inicialização. Ex: "MAC: AA:BB:CC:DD:EE:FF"
// 3. Cole o MAC no firmware V4 do robô em config.h:
//    #define ESPNOW_GATEWAY_MAC {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF}
// 4. Conecte o gateway ao PC via USB. Rode o Python logger apontando
//    para a porta COM deste gateway.
// =========================================================================
//
// PROTOCOLO SERIAL (PC <-> Gateway):
//   PC -> Gateway: "CMD:<payload>\n"   (ex: "CMD:start\n")
//   Gateway -> PC: "TELEM:{json}\n"   (telemetria recebida do robô)
//   Gateway -> PC: "MAC: XX:XX:...\n" (endereço MAC no boot)
//   Gateway -> PC: "DBG:<msg>\n"      (mensagens de debug)
//
// ENTREGA DE COMANDOS:
//   O gateway aprende o MAC do robô pelo primeiro pacote recebido e passa a
//   enviar comandos em UNICAST (com ACK do ESP-NOW), com ate MAX_TENTATIVAS
//   reenvios. Antes de aprender o MAC (ou se o unicast nao for registrado),
//   usa broadcast (FF:FF:...) como fallback.
//
// CANAL ESP-NOW: 11 (definido por ESPNOW_CHANNEL; o robô usa o canal associado)
// =========================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <stdarg.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// O callback de recepção (tarefa do Wi-Fi) imprime TELEM: enquanto o loop()
// imprime DBG:. Sem trava, as linhas se misturavam na Serial e o Python
// descartava as duas. O mutex serializa as escritas.
static SemaphoreHandle_t serialMutex = nullptr;

static void gwPrintf(const char* fmt, ...) {
    char buf[320];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (serialMutex) xSemaphoreTake(serialMutex, portMAX_DELAY);
    Serial.print(buf);
    if (serialMutex) xSemaphoreGive(serialMutex);
}

static void gwPrintln(const char* texto) {
    if (serialMutex) xSemaphoreTake(serialMutex, portMAX_DELAY);
    Serial.println(texto);
    if (serialMutex) xSemaphoreGive(serialMutex);
}

// -------------------------------------------------------------------------
// Configurações
// -------------------------------------------------------------------------
#define SERIAL_BAUD       115200
// Canal Wi-Fi do enlace ESP-NOW (1-13).
// DEVE coincidir com o canal da interface do robô. Como o robô fica associado
// ao AP, o canal efetivo dele é o do AP. Se o canal divergir, o envio falha com
// "Peer channel is not equal to the home channel, send fail!".
// Ajuste para o canal do seu AP (o firmware do robô imprime o canal real no boot,
// na linha "[ESPNOW] Canal atual da interface: N").
#define ESPNOW_CHANNEL    11         // Canal inicial antes da busca automatica
#define MAX_PAYLOAD       250        // Limite ESP-NOW em bytes
#define MAX_TENTATIVAS    5          // Reenvios por comando (unicast com ACK)
#define INTERVALO_RETRY_MS 120       // Espera do ACK antes de reenviar
#define FILA_CMD_TAM      8          // Comandos aguardando envio
// O AP pode trocar de canal (o robo segue o AP). O gateway nao fica associado:
// procura o robo varrendo os canais 1..13 e trava no canal em que receber
// telemetria. Se o enlace ficar mudo por LINK_TIMEOUT_MS, volta a varrer.
#define CANAL_MIN         1
#define CANAL_MAX         13
#define DWELL_CANAL_MS    600
#define LINK_TIMEOUT_MS   6000

// MAC broadcast — fallback antes de aprender o MAC do robô
static uint8_t broadcastMAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// MAC do robô, aprendido pela origem dos pacotes recebidos
static uint8_t robotMAC[6] = {0, 0, 0, 0, 0, 0};
static volatile bool temRoboMAC = false;
static volatile bool novoRoboMAC = false;
static volatile uint32_t ultimoRxMs = 0;

// Rastreamento de canal
static uint8_t canalAtual = ESPNOW_CHANNEL;
static uint8_t canalBusca = ESPNOW_CHANNEL;
static uint32_t canalMudouMs = 0;
static bool enlaceEstavaAtivo = false;

// Fila de comandos PC -> robô
struct CmdBancada {
    char payload[MAX_PAYLOAD + 1];
    uint8_t len;
};
static CmdBancada filaCmd[FILA_CMD_TAM];
static uint8_t filaHead = 0, filaTail = 0, filaCount = 0;

// Estado do envio em andamento
static volatile bool sendDone = false;
static volatile bool sendOk = false;
static bool inFlight = false;
static uint8_t tentativas = 0;
static uint32_t ultimoEnvioMs = 0;

// Buffer para leitura serial
static String serialBuffer = "";

// -------------------------------------------------------------------------
// Callback: dados recebidos via ESP-NOW (do robô -> gateway)
// Compatível com ESP-IDF v4 (Arduino ESP32 core 2.x) e v5 (core 3.x)
// -------------------------------------------------------------------------
#if defined(ESP_IDF_VERSION_MAJOR) && ESP_IDF_VERSION_MAJOR >= 5
void OnDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    const uint8_t* src = info ? info->src_addr : nullptr;
#else
void OnDataRecv(const uint8_t* mac_addr, const uint8_t* data, int len) {
    const uint8_t* src = mac_addr;
#endif
    // Aprende o MAC do robô para responder em unicast (com ACK).
    if (src && !temRoboMAC) {
        memcpy(robotMAC, src, 6);
        temRoboMAC = true;
        novoRoboMAC = true;
    }
    ultimoRxMs = millis();

    // Converte o payload de bytes para string (JSON)
    // O robô envia texto JSON terminado em '\0' ou preenchido com zeros
    char buf[MAX_PAYLOAD + 1];
    int copyLen = (len < MAX_PAYLOAD) ? len : MAX_PAYLOAD;
    memcpy(buf, data, copyLen);
    buf[copyLen] = '\0';

    // Remove zeros e espaços à direita (padding do struct)
    int end = copyLen - 1;
    while (end >= 0 && (buf[end] == '\0' || buf[end] == ' ')) {
        end--;
    }
    buf[end + 1] = '\0';

    // Encaminha ao PC via Serial no formato "TELEM:{json}"
    gwPrintf("TELEM:%s\n", buf);
}

// -------------------------------------------------------------------------
// Callback de envio: o parâmetro mudou no ESP-IDF 5.5.
// -------------------------------------------------------------------------
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void OnDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status) {
#else
void OnDataSent(const uint8_t* mac_addr, esp_now_send_status_t status) {
#endif
    sendOk = (status == ESP_NOW_SEND_SUCCESS);
    sendDone = true;
}

// -------------------------------------------------------------------------
// Helpers de fila e envio
// -------------------------------------------------------------------------
static void enfileirarComando(const char* payload, uint8_t len) {
    if (len == 0 || len > MAX_PAYLOAD) return;
    if (filaCount >= FILA_CMD_TAM) {
        gwPrintln("DBG:ERRO fila de comandos cheia; comando descartado");
        return;
    }
    memcpy(filaCmd[filaTail].payload, payload, len);
    filaCmd[filaTail].payload[len] = '\0';
    filaCmd[filaTail].len = len;
    filaTail = (filaTail + 1) % FILA_CMD_TAM;
    filaCount++;
}

static void registrarPeerRobo() {
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, robotMAC, 6);
    // Canal 0 = segue o canal atual da interface (o gateway varre canais).
    peerInfo.channel  = 0;
    peerInfo.encrypt  = false;
    peerInfo.ifidx    = WIFI_IF_STA;
    esp_err_t r = esp_now_add_peer(&peerInfo);
    if (r == ESP_OK || r == ESP_ERR_ESPNOW_EXIST) {
        gwPrintf("DBG:Robo aprendido %02X:%02X:%02X:%02X:%02X:%02X (unicast)\n",
                 robotMAC[0], robotMAC[1], robotMAC[2],
                 robotMAC[3], robotMAC[4], robotMAC[5]);
    } else {
        gwPrintf("DBG:Falha ao registrar robo em unicast: %d\n", r);
    }
}

static void enviarComandoAtual(uint32_t now) {
    if (filaCount == 0) return;

    CmdBancada& c = filaCmd[filaHead];

    if (inFlight) {
        bool concluiu = (sendDone && sendOk) || (now - ultimoEnvioMs >= INTERVALO_RETRY_MS);
        if (!concluiu) return;
        if (sendDone && sendOk) {
            gwPrintln("DBG:CMD enviado com sucesso");
            filaHead = (filaHead + 1) % FILA_CMD_TAM;
            filaCount--;
            inFlight = false;
            tentativas = 0;
            sendDone = false;
            return;
        }
        // Sem ACK a tempo: reenvia ou desiste.
        inFlight = false;
        sendDone = false;
        if (tentativas >= MAX_TENTATIVAS) {
            gwPrintln("DBG:ERRO ao enviar CMD via ESP-NOW (sem ACK)");
            filaHead = (filaHead + 1) % FILA_CMD_TAM;
            filaCount--;
            tentativas = 0;
            return;
        }
    }

    const uint8_t* destino = temRoboMAC ? robotMAC : broadcastMAC;
    sendDone = false;
    sendOk = false;
    esp_err_t result = esp_now_send(destino, (const uint8_t*)c.payload, c.len);
    if (result != ESP_OK) {
        gwPrintf("DBG:Erro esp_now_send: %d\n", result);
        filaHead = (filaHead + 1) % FILA_CMD_TAM;
        filaCount--;
        tentativas = 0;
        return;
    }
    tentativas++;
    ultimoEnvioMs = now;
    inFlight = true;
}

// -------------------------------------------------------------------------
// setup()
// -------------------------------------------------------------------------
void setup() {
    Serial.begin(SERIAL_BAUD);
    serialMutex = xSemaphoreCreateMutex();
    delay(500);

    gwPrintln("DBG:Iniciando Gateway ESP-NOW...");

    // Inicializa Wi-Fi em modo estação (STA), sem conectar a nenhuma rede
    // ESP-NOW opera no canal Wi-Fi mesmo sem conexão
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();  // Garante que não está tentando conectar a nada
    esp_wifi_set_ps(WIFI_PS_NONE);

    // O canal Wi-Fi do enlace. Comeca em ESPNOW_CHANNEL; o loop varre os
    // canais 1..13 ate encontrar a telemetria do robo (o canal efetivo do
    // robo e' o do AP, que pode mudar).
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    canalAtual = ESPNOW_CHANNEL;
    canalBusca = ESPNOW_CHANNEL;
    canalMudouMs = millis();

    // Obtém o MAC DEPOIS do modo Wi-Fi estar ativo; antes disso o driver
    // retorna 00:00:00:00:00:00.
    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    gwPrintf("MAC: %02X:%02X:%02X:%02X:%02X:%02X\r\n",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    gwPrintf("DBG:Canal ESP-NOW: %d\r\n", ESPNOW_CHANNEL);

    // Inicializa ESP-NOW
    if (esp_now_init() != ESP_OK) {
        gwPrintln("DBG:ERRO ao inicializar ESP-NOW! Reiniciando...");
        delay(2000);
        ESP.restart();
    }

    // Registra callbacks
    esp_now_register_recv_cb(OnDataRecv);
    esp_now_register_send_cb(OnDataSent);

    // Registra peer broadcast (FF:FF:FF:FF:FF:FF) como fallback.
    // Canal 0 = segue o canal atual (necessario para a varredura de canais).
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, broadcastMAC, 6);
    peerInfo.channel  = 0;
    peerInfo.encrypt  = false;
    peerInfo.ifidx    = WIFI_IF_STA;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        gwPrintln("DBG:ERRO ao registrar peer broadcast");
    } else {
        gwPrintln("DBG:Peer broadcast registrado");
    }

    gwPrintln("DBG:Gateway pronto. Aguardando dados...");
}

// -------------------------------------------------------------------------
// loop()
// -------------------------------------------------------------------------
void loop() {
    uint32_t now = millis();

    if (novoRoboMAC) {
        novoRoboMAC = false;
        registrarPeerRobo();
    }

    // Enlace ativo = telemetria recente (o robo transmite 2 Hz parado).
    bool enlaceAtivo = temRoboMAC && (now - ultimoRxMs < LINK_TIMEOUT_MS);
    if (enlaceAtivo) {
        if (!enlaceEstavaAtivo) {
            enlaceEstavaAtivo = true;
            gwPrintf("DBG:Enlace ESP-NOW ativo no canal %u\n", canalAtual);
        }
    } else {
        enlaceEstavaAtivo = false;
        if (now - canalMudouMs >= DWELL_CANAL_MS) {
            canalBusca = (canalBusca >= CANAL_MAX) ? CANAL_MIN : (uint8_t)(canalBusca + 1);
            if (esp_wifi_set_channel(canalBusca, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
                canalAtual = canalBusca;
            }
            canalMudouMs = now;
        }
    }

    // Lê linha da Serial (do PC para o gateway)
    // Formato esperado: "CMD:<payload>\n"
    while (Serial.available()) {
        char c = (char)Serial.read();

        if (c == '\n') {
            serialBuffer.trim();

            if (serialBuffer.startsWith("CMD:")) {
                String payload = serialBuffer.substring(4);
                payload.trim();
                if (payload.length() > 0 && payload.length() <= MAX_PAYLOAD) {
                    enfileirarComando(payload.c_str(), (uint8_t)payload.length());
                } else if (payload.length() > MAX_PAYLOAD) {
                    gwPrintln("DBG:ERRO: payload muito longo (>250 bytes)");
                }
            }

            serialBuffer = "";
        } else if (c == '\r') {
            // Ignora carriage return
        } else {
            if (serialBuffer.length() < MAX_PAYLOAD + 10) {
                serialBuffer += c;
            }
        }
    }

    enviarComandoAtual(now);

    // Pequeno yield para não bloquear o watchdog
    yield();
}
