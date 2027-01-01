#!/usr/bin/env python3
"""Testes das ferramentas de telemetria (sem robô, sem rede).

Cobrem o que já quebrou de verdade: o replay de dump para CSV já falhou
duas vezes quando o número de colunas mudou (12 -> 13 -> 14). Estes testes
travam o formato.

Rode com:
    python -m unittest discover -s tests/python -v
"""
import csv
import io
import json
import glob
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

RAIZ = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(RAIZ / "robo_monitor"))

import gateway_espnow          # noqa: E402
import robo_ws_logger          # noqa: E402

FIXTURE = RAIZ / "tests" / "fixtures" / "dump_exemplo.txt"
FIRMWARE = RAIZ / "firmware_robo2wd_v6"


class TestReplayDump(unittest.TestCase):
    """O dump do gravador (RAM) precisa virar CSV com o formato vigente."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.saida = pathlib.Path(self.tmp.name) / "replay.csv"
        robo_ws_logger.replay_dump(FIXTURE, self.saida)
        with open(self.saida, newline="", encoding="utf-8") as f:
            self.linhas = list(csv.reader(f))

    def tearDown(self):
        self.tmp.cleanup()

    def test_cabecalho_tem_17_colunas(self):
        # Mesmo esquema do dump novo (REC + 17): o CSV do replay tem 17 colunas.
        # O CSV do gateway tem 18 porque inclui total_lados ("of").
        self.assertEqual(len(self.linhas[0]), 17, "CSV com número de colunas diferente do dump")

    def test_cabecalho_inclui_yaw_abs(self):
        self.assertIn("yaw_abs_deg", self.linhas[0],
                      "coluna do rumo global sumiu — o mapa 2D depende dela")

    def test_cabecalho_inclui_diagnostico(self):
        # Diagnostico IMU x odometria: sem essas colunas não dá para conferir
        # o rumo do giroscopio contra os encoders.
        for col in ("yaw_odom_deg", "diverg_deg", "gyro_bias_dps"):
            self.assertIn(col, self.linhas[0], "coluna de diagnóstico ausente: " + col)

    def test_cabecalho_primeira_coluna(self):
        self.assertEqual(self.linhas[0][0], "timestamp_ms")

    def test_numero_de_amostras(self):
        recs = [l for l in FIXTURE.read_text(encoding="utf-8").splitlines()
                if l.startswith("REC,")]
        self.assertEqual(len(self.linhas) - 1, len(recs),
                         "perdeu ou inventou amostras no replay")

    def test_replay_formato_novo_com_yaw_real(self):
        # Formato vigente (15/12/2026): REC + 17 campos, com yaw_real_deg.
        novo = pathlib.Path(self.tmp.name) / "novo.txt"
        linha = ("REC,1000,RETA,1,10.00,40.00,35.00,5.00,0.000,45.00,"
                 "10.0,10.0,100,100,1000,1200,1200,20.0")
        novo.write_text(linha + "\n", encoding="utf-8")
        robo_ws_logger.replay_dump(novo, self.saida)
        with open(self.saida, newline="", encoding="utf-8") as f:
            linhas = list(csv.reader(f))
        self.assertEqual(len(linhas[0]), 17, "CSV do replay sem a coluna yaw_real")
        self.assertEqual(linhas[1][4], "40.00", "yaw_abs_deg mudou de posição")
        self.assertEqual(linhas[1][8], "45.00", "yaw_real_deg nao preservado")

    def test_valores_preservados(self):
        recs = [l.split(",") for l in FIXTURE.read_text(encoding="utf-8").splitlines()
                if l.startswith("REC,")]
        # a linha do CSV é a REC sem o prefixo "REC" e com yaw_real_deg
        # acrescentado (legado: preenchido com yawAbs)
        # No legado a coluna yaw_real é inserida depois de gyro_bias_dps:
        # comparar tudo menos essa posição.
        self.assertEqual(self.linhas[1][:8] + self.linhas[1][9:], recs[0][1:])
        self.assertEqual(self.linhas[-1][:8] + self.linhas[-1][9:], recs[-1][1:])
        self.assertEqual(self.linhas[1][8], recs[0][4], "yaw_real deve espelhar yawAbs no legado")



class TestResumoSegmentos(unittest.TestCase):
    """Etapa 3: resumos por segmento no replay e no logger remoto."""

    def test_replay_grava_resumos_em_arquivo_separado(self):
        with tempfile.TemporaryDirectory() as tmp:
            entrada = pathlib.Path(tmp) / "dump.txt"
            entrada.write_text(
                "REC,1000,RETA,1,10.00,40.00,35.00,5.00,0.000,45.00,"
                "10.0,10.0,100,100,1000,1200,1200,20.0\n"
                "SEG,2000,1,reta,1000,1500,2000,100,120,100,120,"
                "45.00,45.50,0.50,7.80,0\n",
                encoding="utf-8",
            )
            saida = pathlib.Path(tmp) / "replay.csv"
            n = robo_ws_logger.replay_dump(entrada, saida)
            self.assertEqual(n, 1)

            with open(saida, newline="", encoding="utf-8") as f:
                amostras = list(csv.reader(f))
            self.assertEqual(len(amostras[0]), 17, "CSV de amostras mudou de colunas")
            self.assertEqual(len(amostras), 2)

            seg = pathlib.Path(tmp) / "replay_segmentos.csv"
            self.assertTrue(seg.exists(), "resumo não foi gravado")
            with open(seg, newline="", encoding="utf-8") as f:
                linhas = list(csv.reader(f))
            self.assertEqual(len(linhas[0]), 15, "cabeçalho do resumo")
            self.assertEqual(len(linhas), 2)
            self.assertEqual(linhas[1][0], "2000")
            self.assertEqual(linhas[1][1], "1")
            self.assertEqual(linhas[1][2], "reta")
            self.assertEqual(linhas[1][3:6], ["1000", "1500", "2000"])
            self.assertEqual(linhas[1][6:10], ["100", "120", "100", "120"])
            self.assertEqual(linhas[1][10:15], ["45.00", "45.50", "0.50", "7.80", "0"])

    def test_replay_sem_resumo_nao_cria_arquivo(self):
        with tempfile.TemporaryDirectory() as tmp:
            entrada = pathlib.Path(tmp) / "dump.txt"
            entrada.write_text(
                "REC,1000,RETA,1,10.00,40.00,35.00,5.00,0.000,45.00,"
                "10.0,10.0,100,100,1000,1200,1200,20.0\n",
                encoding="utf-8",
            )
            saida = pathlib.Path(tmp) / "replay.csv"
            robo_ws_logger.replay_dump(entrada, saida)
            self.assertFalse((pathlib.Path(tmp) / "replay_segmentos.csv").exists(),
                             "não deveria criar resumo sem linhas SEG")

    def test_resumo_linha_mapeia_as_chaves(self):
        linha = robo_ws_logger.resumo_linha({
            "rs": 2000, "rl": 3, "rtype": 1, "rti": 1000, "rtc": 1500, "rte": 2000,
            "rc1": 10, "rc2": 20, "re1": 30, "re2": 40,
            "ryc": 1.0, "rye": 2.0, "ri": 1.0, "rv": 7.5, "rst": 1,
        })
        self.assertEqual(linha, ["2000", "3", "1", "1000", "1500", "2000",
                                "10", "20", "30", "40", "1.0", "2.0", "1.0",
                                "7.5", "1"])

    def test_logger_grava_resumo_uma_vez_por_ts(self):
        logger = object.__new__(robo_ws_logger.RoboLogger)
        buf_seg = io.StringIO()
        logger._escritor_seg = csv.writer(buf_seg)
        logger._escritor_seg.writerow(robo_ws_logger.CABECALHO_SEGMENTOS)
        logger._arquivo_seg = buf_seg
        logger._ultimo_resumo_ts = 0
        buf_csv = io.StringIO()
        logger._escritor_csv = csv.writer(buf_csv)
        logger._arquivo_csv = buf_csv
        logger.total_pacotes = 0

        base = {
            "ts": 1, "st": "CONCLUIDO", "sd": 1, "of": 4,
            "rs": 5000, "rl": 1, "rtype": 0, "rti": 1000, "rtc": 1500, "rte": 2000,
            "rc1": 100, "rc2": 120, "re1": 100, "re2": 120,
            "ryc": 45.0, "rye": 45.5, "ri": 0.5, "rv": 7.8, "rst": 0,
        }
        logger._processar_mensagem(json.dumps(base))
        logger._processar_mensagem(json.dumps(base))   # duplicata: ignorada
        self.assertEqual(buf_seg.getvalue().count("\n"), 2, "esperado header + 1 resumo")

        base2 = dict(base, rs=6000, rte=2500)
        logger._processar_mensagem(json.dumps(base2))
        self.assertEqual(buf_seg.getvalue().count("\n"), 3, "novo resumo deveria gravar")


class TestConsistenciaDeFormato(unittest.TestCase):
    """O dump, o logger e o gateway precisam falar o mesmo formato."""

    def test_gateway_csv_tem_17_colunas(self):
        # O CSV do gateway inclui total_lados (campo "of" do JSON), por isso
        # tem uma coluna a mais que o CSV do replay.
        self.assertEqual(gateway_espnow.CABECALHO_CSV, [
            "timestamp_ms", "estado", "lado", "total_lados", "yaw_deg",
            "yaw_abs_deg", "yaw_odom_deg", "diverg_deg", "gyro_bias_dps",
            "rpm_esq", "rpm_dir", "ticks_esq", "ticks_dir",
            "ticks_alvo", "pwm_esq_us", "pwm_dir_us", "rpm_alvo",
        ])

    def test_logger_le_a_chave_yawAbs(self):
        src = (RAIZ / "robo_monitor" / "robo_ws_logger.py").read_text(encoding="utf-8")
        self.assertIn('"yawAbs"', src, "logger não lê mais o yawAbs do JSON")

    def test_gateway_le_a_chave_yawAbs(self):
        src = (RAIZ / "robo_monitor" / "gateway_espnow.py").read_text(encoding="utf-8")
        self.assertIn('"yawAbs"', src, "gateway não lê mais o yawAbs do JSON")

    def test_firmware_emite_yawAbs(self):
        src = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        self.assertIn('doc["yawAbs"]', src, "firmware não emite mais yawAbs no WebSocket")
        # No .ino o JSON e montado com aspas escapadas: \"yawAbs\"
        ino = (FIRMWARE / "firmware_robo2wd_v6.ino").read_text(encoding="utf-8")
        self.assertIn('yawAbs', ino, "firmware não envia mais o rumo global no ESP-NOW")
        self.assertIn('pkt.yawAbs', ino, "pacote de telemetria sem o rumo global")

    def test_dump_usa_yaw_abs(self):
        src = (FIRMWARE / "telemetry_recorder.h").read_text(encoding="utf-8")
        self.assertIn("yaw_abs_deg", src, "cabeçalho do dump sem a coluna do rumo global")

    def test_dashboard_nao_usa_cdn(self):
        src = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        self.assertNotIn("https://", src, "dashboard voltou a depender de recurso externo")
        self.assertIn('/chartjs.min.js', src)

    def test_porta_websocket_do_dashboard_bate_com_servidor(self):
        config = (FIRMWARE / "config.h").read_text(encoding="utf-8")
        dashboard = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        servidor = re.search(r"#define WIFI_WS_PORT\s+(\d+)", config)
        cliente = re.search(r"location\.hostname \+ ':(\d+)/'", dashboard)
        self.assertIsNotNone(servidor, "porta WebSocket não definida no config.h")
        self.assertIsNotNone(cliente, "porta WebSocket do dashboard não encontrada")
        self.assertEqual(servidor.group(1), cliente.group(1),
                         "dashboard e servidor WebSocket usam portas diferentes")


class TestDashboardJS(unittest.TestCase):
    """O JS do dashboard vive embutido num header .h. Um erro de sintaxe faz a
    pagina inteira parar de funcionar (os graficos congelam, sem nenhum aviso)
    — foi exatamente o que aconteceu. Este teste compila o script com node."""

    def _js_do_dashboard(self):
        src = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        m = re.search(r'R"rawliteral\((.*?)\)rawliteral"', src, re.S)
        if m is None:
            self.fail("nao achei o bloco DASHBOARD_HTML")
        html = m.group(1)
        m2 = re.search(r"<script>(.*?)</script>", html, re.S)
        if m2 is None:
            self.fail("nao achei o <script> inline do dashboard")
        return m2.group(1)

    def _achar_node(self):
        """Encontra um node que funcione. O 'node' do PATH pode ser um shim do
        nvm que nao executa nada ('No active Node.js version is configured'),
        entao tambem tentamos o node embarcado nas tools do Hermes."""
        candidatos = []
        achado = shutil.which("node")
        if achado:
            candidatos.append(achado)
        candidatos += sorted(glob.glob(os.path.expandvars(
            r"%LOCALAPPDATA%\hermes\tools\node-*\node.exe")))
        for cand in candidatos:
            try:
                r = subprocess.run([cand, "--version"],
                                   capture_output=True, text=True, timeout=20)
                if r.returncode == 0 and r.stdout.strip():
                    return cand
            except Exception:
                continue
        return None

    def test_js_do_dashboard_compila(self):
        js = self._js_do_dashboard()
        node = self._achar_node()
        if not node:
            self.skipTest("nenhum node funcional para validar a sintaxe do JS")
        with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False,
                                         encoding="utf-8") as f:
            f.write(js)
            caminho = f.name
        try:
            r = subprocess.run([node, "--check", caminho],
                               capture_output=True, text=True)
        finally:
            os.unlink(caminho)
        self.assertEqual(r.returncode, 0,
                         "JS do dashboard com erro de sintaxe:\n" + r.stderr)

    def test_dashboard_tem_painel_de_diagnostico(self):
        js = self._js_do_dashboard()
        for trecho in ("atualizarDiag", "inercia", "yawReal"):
            self.assertIn(trecho, js, "painel de diagnostico sem " + trecho)

    def test_dashboard_distingue_divergencia_no_corte_e_final(self):
        js = self._js_do_dashboard()
        self.assertIn("dif. no corte", js)
        self.assertIn("dif. real−odom", js)

    def test_dashboard_mostra_concluido_sem_lado_extra(self):
        js = self._js_do_dashboard()
        self.assertIn("rotularSegmento", js)
        self.assertIn("rotularSegmento(d.st, d.sd, d.of)", js)
        self.assertIn("st === 'CONCLUIDO'", js)
        self.assertIn("st === 'EMERGENCIA' || st === 'FALHA'", js)
        # Não pode exibir o lado interno (5) no estado final.
        self.assertNotIn("? 'Concluído' : 'Lado '+d.sd+' de '+d.of", js)

    def test_mapa_usa_o_rumo_real(self):
        # O rastro do mapa tem de usar yawReal (corte + inercia). Com yawAbs o
        # traco sai torto, ~5 graus por pivo a menos.
        js = self._js_do_dashboard()
        m = re.search(r"function updateOdometry\(d\)\s*\{(.*?)\n\}", js, re.S)
        if m is None:
            self.fail("nao achei updateOdometry")
        corpo = m.group(1)
        self.assertIn("d.yawReal !== undefined) ? d.yawReal", corpo,
                      "mapa nao esta usando yawReal (rumo real, com inercia)")
        self.assertIn("yawParaRumo(rumoReal)", corpo,
                      "mapa nao esta integrando o rumo real")

    def test_stop_via_ws_usa_fila_de_comandos(self):
        # Item 9: comandos WS e ESP-NOW entram na mesma FilaComandos; STOP tem
        # flag dedicada (nao depende de espaco na fila) e limpa o que veio antes.
        src = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        ino = (FIRMWARE / "firmware_robo2wd_v6.ino").read_text(encoding="utf-8")
        fila = (FIRMWARE / "fila_comandos.h").read_text(encoding="utf-8")
        self.assertIn("comandoDeTexto(msg, CANAL_WS, cmd)", src)
        self.assertIn("_filaCmd->registrar(cmd)", src)
        self.assertNotIn("_newCommand", src,
                         "slot unico antigo nao pode voltar ao handler WS")
        self.assertIn("if (c.tipo == 'x')", fila)
        self.assertIn("sinalizarStop()", fila)
        self.assertIn("filaComandos.consumirStop()", ino,
                      "loop deve consumir STOP antes da fila")
        self.assertNotIn("hasNewCommand", ino)

    def test_dump_remoto_nao_escreve_no_ws_pelo_loop(self):
        # Item 9: o loop so enfileira linhas de dump; a tarefa de rede e' a
        # unica dona do WebSocket/ESP-NOW.
        ino = (FIRMWARE / "firmware_robo2wd_v6.ino").read_text(encoding="utf-8")
        self.assertNotIn("wirelessTelem.sendRaw", ino)
        self.assertIn("wirelessTelem.enfileirarDumpLinha", ino)
        self.assertIn("processarDumpRemoto", ino)
        self.assertIn("wirelessTelem.setHookDumpEspNow", ino)
        self.assertIn("espnow.setFilaComandos(&filaComandos)", ino)

    def test_espnow_usa_a_mesma_fila_de_comandos(self):
        src = (FIRMWARE / "espnow_link.h").read_text(encoding="utf-8")
        self.assertIn("setFilaComandos", src)
        self.assertIn("comandoDeTexto(cmd, CANAL_ESPNOW, c)", src)
        self.assertIn("_fila->registrar(c)", src)
        self.assertNotIn("hasCommand", src,
                         "slot unico de comando ESP-NOW nao pode voltar")

    def test_dashboard_tem_botao_de_stop(self):
        html = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        self.assertIn('sendCmd(\'stop\')', html, "dashboard sem botao de STOP")

    def test_dashboard_tem_diagnostico_de_pivo_360(self):
        html = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        fila = (FIRMWARE / "fila_comandos.h").read_text(encoding="utf-8")
        self.assertIn('id="btnPivo360"', html)
        self.assertIn("sendCmd('q')", html)
        self.assertIn('strcmp(tok, "pivo360") == 0', fila)
        self.assertIn('id="btnPivo360Horario"', html)
        self.assertIn("sendCmd('w')", html)
        self.assertIn('strcmp(tok, "pivo360r") == 0', fila)

    def test_dashboard_tem_reta_diagnostica_em_re(self):
        html = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        ino = (FIRMWARE / "firmware_robo2wd_v6.ino").read_text(encoding="utf-8")
        fila = (FIRMWARE / "fila_comandos.h").read_text(encoding="utf-8")
        self.assertIn('id="btnRetaRe"', html)
        self.assertIn("sendCmd('b')", html)
        self.assertIn('strcmp(tok, "retare") == 0', fila)
        self.assertIn('case \'b\': cmdTxt = "retare"', ino)
        self.assertIn('aplicarTrimRpm(g_sentidoReta * rpmTrapezio, TRIM_RODA_M1)', ino)
        self.assertIn('aplicarTrimRpm(g_sentidoReta * rpmTrapezio, TRIM_RODA_M2)', ino)

    def test_dashboard_exporta_yaw_odom_final_com_inercia(self):
        html = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        self.assertIn("yawOdomFinal = d.yawOdom + inerciaOdom", html)
        self.assertIn("yawOdomFinal,diverg", html)
        self.assertIn("rumo odom final", html)

    def test_dashboard_tem_zoom_horizontal_nos_3_graficos(self):
        js = self._js_do_dashboard()
        src = (FIRMWARE / "wifi_telemetry.h").read_text(encoding="utf-8")
        # Um controle por gráfico, com zoom in/out/reset e label de janela.
        for k in ("rpm", "yaw", "pwm"):
            self.assertIn("id=\"zoom-" + k + "\"", src,
                          "grafico " + k + " sem label de zoom")
            self.assertIn("zoom('" + k + "',-1)", src,
                          "grafico " + k + " sem botao de zoom in")
            self.assertIn("zoom('" + k + "',1)", src,
                          "grafico " + k + " sem botao de zoom out")
            self.assertIn("resetZoom('" + k + "')", src,
                          "grafico " + k + " sem botao de reset")
        # O zoom deve atuar sobre um historico maior que a janela visivel,
        # senao o botao "+" nao tem dados antigos para mostrar.
        for trecho in ("const HIST = 2400", "ZOOM_STEPS", "function zoom(",
                       "function redraw(", "for (const k in charts) zoomLabel(k)"):
            self.assertIn(trecho, js, "logica de zoom sem " + trecho)
        self.assertIn("pushPoint('rpm'", js, "handle() nao alimenta o zoom de RPM")
        # Graficos nao devem receber amostras ociosas (2 Hz parado), senao a
        # serie real some para a esquerda; e devem reiniciar na nova execucao.
        for trecho in ("ESTADOS_GRAFICO", "ultimoEstadoGraf", "tInicioExecGraf",
                       "if (ESTADOS_GRAFICO.includes(d.st))"):
            self.assertIn(trecho, js, "filtro de amostras ociosas sem " + trecho)


class TestEspNowLimitesEGateway(unittest.TestCase):
    """Correcoes do enlace ESP-NOW: JSON sem truncar, modem sleep, gateway."""

    def test_espnow_telemetria_cabe_no_limite_sem_truncar(self):
        # JSON grande demais era cortado em 249 bytes e virava JSON invalido
        # no gateway (CSV vazio). O firmware precisa ter o fallback reduzido
        # e o enlace nao pode mais truncar silenciosamente.
        ino = (FIRMWARE / "firmware_robo2wd_v6.ino").read_text(encoding="utf-8")
        link = (FIRMWARE / "espnow_link.h").read_text(encoding="utf-8")
        self.assertIn("ESPNOW_MAX_PAYLOAD - 1", ino)
        self.assertIn("if (n > 0 && n > LIMITE)", ino)
        self.assertIn("if (n > 0 && n <= LIMITE)", ino)
        self.assertNotIn("n = ESPNOW_MAX_PAYLOAD - 1", link,
                         "enlace voltou a truncar o JSON no meio")

    def test_espnow_desativa_modem_sleep_e_gateway_usa_unicast(self):
        link = (FIRMWARE / "espnow_link.h").read_text(encoding="utf-8")
        gw = (RAIZ / "gateway_espnow" / "gateway_espnow.ino").read_text(encoding="utf-8")
        self.assertIn("WIFI_PS_NONE", link)
        self.assertIn("robotMAC", gw)
        self.assertIn("MAX_TENTATIVAS", gw)
        self.assertIn("esp_now_add_peer", gw)

    def test_fusao_ativa_e_realimenta_erro_de_rumo_na_reta(self):
        # Item 3 da analise de 30/12/2026: filtro complementar sai do modo
        # sombra e o erro de rumo da reta passa a usar o rumo fundido.
        config = (FIRMWARE / "config.h").read_text(encoding="utf-8")
        ino = (FIRMWARE / "firmware_robo2wd_v6.ino").read_text(encoding="utf-8")
        self.assertRegex(config, r"#define\s+FUSAO_SENSORIAL_ATIVA\s+1\b")
        self.assertIn("g_yawStartGlobal = yawGlobalAtivo()", ino)
        self.assertIn("normalizarAngulo180(yawGlobalAtivo() - g_yawStartGlobal)", ino)

    def test_espnow_telemetria_em_unicast_para_o_gateway(self):
        # Item 7 da analise de 30/12/2026: telemetria deixa de ser broadcast
        # (sem ACK) e passa a usar o MAC do gateway em unicast.
        config = (FIRMWARE / "config.h").read_text(encoding="utf-8")
        self.assertRegex(
            config,
            r"#define\s+ESPNOW_GATEWAY_MAC\s+\{0x3C,\s*0x71,\s*0xBF,\s*0x9D,\s*0x54,\s*0x68\}")

    def test_reconhece_linhas_de_dump(self):
        for linha in ("REC,1000,RETA,1", "SEG,2000,1,reta",
                      "[SEG] Resumos de segmento", "ts_ms,lado,tipo",
                      "[REC] Dump concluido."):
            self.assertTrue(gateway_espnow.eh_linha_de_dump(linha), linha)
        self.assertFalse(gateway_espnow.eh_linha_de_dump('{"ts":1}'))

    def test_salva_dump_em_arquivo_e_telemetria_no_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = pathlib.Path(tmp) / "saida.csv"
            ponte = gateway_espnow.GatewayPonte("COM0", 115200, csv_path)
            ponte._abrir_csv()
            ponte._processar_telem('{"ts":1,"st":"RETA","yawAbs":10.0}')
            ponte._processar_telem("[SEG] Resumos de segmento")
            ponte._processar_telem("REC,1000,RETA,1,10.00")
            ponte._processar_telem("SEG,2000,1,reta")
            ponte._processar_telem("[REC] Dump concluido.")
            ponte._csv_file.close()
            if ponte._dump_file:
                ponte._dump_file.close()
            with open(csv_path, newline="", encoding="utf-8") as f:
                csv_linhas = list(csv.reader(f))
            self.assertEqual(len(csv_linhas), 2, "CSV deve ter cabecalho + 1 telemetria")
            self.assertEqual(csv_linhas[1][0], "1")
            dump_path = pathlib.Path(tmp) / "saida_dump.txt"
            self.assertTrue(dump_path.exists(), "dump nao foi salvo")
            dump = dump_path.read_text(encoding="utf-8").splitlines()
            self.assertIn("REC,1000,RETA,1,10.00", dump)
            self.assertIn("SEG,2000,1,reta", dump)
            self.assertIn("[REC] Dump concluido.", dump)


class TestFormatStrings(unittest.TestCase):
    """Toda snprintf/printf do firmware com conversoes tem de ter o numero
    certo de argumentos.

    Motivo: o dump do gravador tinha 17 conversoes para 16 argumentos —
    comportamento indefinido no snprintf e uma coluna espúria no CSV remoto.
    A toolchain do ESP32 não reclamou; este teste reclama.
    """

    CONV = re.compile(
        r"%(?:%|[-+ #0]*(?:\*|\d+)?(?:\.\*|\.\d+)?"
        r"(?:hh|h|ll|l|z|j|t)?[diouxXeEfFgGaAcspn])")
    LIT = re.compile(r'"((?:[^"\\]|\\.)*)"')

    def _chamadas(self, src):
        for m in re.finditer(r"\b(?:snprintf|printf)\s*\(", src):
            i = m.end() - 1
            depth = 0
            while i < len(src):
                c = src[i]
                if c == "(":
                    depth += 1
                elif c == ")":
                    depth -= 1
                    if depth == 0:
                        break
                i += 1
            yield src[m.end():i]

    @staticmethod
    def _divide_args(s):
        partes, depth, cur, aspas = [], 0, "", None
        i, pilha = 0, []
        while i < len(s):
            c = s[i]
            if aspas:
                cur += c
                if c == aspas and s[i - 1] != "\\":
                    aspas = None
            elif c in "\"'":
                aspas, cur = c, cur + c
            elif c == "(":
                # F("...") e' transparente (macro do Arduino)
                t = (i > 0 and s[i - 1] == "F" and i + 1 < len(s) and s[i + 1] == '"')
                pilha.append(t)
                if not t:
                    depth += 1
                cur += c
            elif c == ")":
                t = pilha.pop() if pilha else False
                if not t:
                    depth -= 1
                cur += c
            elif c == "," and depth == 0:
                partes.append(cur.strip())
                cur = ""
            else:
                cur += c
            i += 1
        if cur.strip():
            partes.append(cur.strip())
        return partes

    @staticmethod
    def _e_literal(a):
        a = a.strip()
        if a.startswith("F(") and a.endswith(")"):
            a = a[2:-1].strip()
        return a.startswith('"')

    def test_conversoes_batem_com_argumentos(self):
        problemas = []
        for arq in sorted(list(FIRMWARE.glob("*.h")) + list(FIRMWARE.glob("*.ino"))):
            src = arq.read_text(encoding="utf-8", errors="replace")
            for corpo in self._chamadas(src):
                args = self._divide_args(corpo)
                if len(args) >= 3 and self._e_literal(args[2]):   # snprintf(buf,n,fmt,...)
                    fmt, nvar = "".join(self.LIT.findall(args[2])), len(args) - 3
                elif len(args) >= 1 and self._e_literal(args[0]):  # printf(fmt,...)
                    fmt, nvar = "".join(self.LIT.findall(args[0])), len(args) - 1
                else:
                    continue
                convs = [m.group(0) for m in self.CONV.finditer(fmt)]
                nvar += sum(c.count("*") for c in convs)   # %* consome arg extra
                if not convs and nvar == 0:
                    continue
                if len(convs) != nvar:
                    problemas.append("%s: %d conversoes x %d args (%s...)" %
                                     (arq.name, len(convs), nvar, fmt[:40]))
        self.assertEqual(problemas, [],
                         "conversoes em desacordo com os argumentos:\n" +
                         "\n".join(problemas))


if __name__ == "__main__":
    unittest.main(verbosity=2)
