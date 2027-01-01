#!/usr/bin/env python3
"""Teste do rótulo de segmento no dashboard (Etapa 4 do plano).

O dashboard embarcado é JavaScript; a lógica de exibição foi extraída para
`rotularSegmento()` para que seja testável sem flaschar o robô. O teste
extrai a função do header e a executa com Node (se houver); sem Node, pula.

Rode com:
    python -m unittest discover -s tests/python -v
"""
import glob
import os
import pathlib
import re
import shutil
import subprocess
import tempfile
import unittest

RAIZ = pathlib.Path(__file__).resolve().parents[2]
DASHBOARD = RAIZ / "firmware_robo2wd_v6" / "wifi_telemetry.h"


def achar_node():
    """Node do PATH ou o node embarcado nas tools do Hermes (o shim do nvm
    no PATH pode nao executar nada sem versao ativa configurada)."""
    candidatos = []
    achado = shutil.which("node")
    if achado:
        candidatos.append(achado)
    candidatos += sorted(glob.glob(os.path.expandvars(
        r"%LOCALAPPDATA%\hermes\tools\node-*\node.exe")))
    for cand in candidatos:
        try:
            r = subprocess.run([cand, "--version"], capture_output=True,
                               text=True, timeout=20)
            if r.returncode == 0 and r.stdout.strip():
                return cand
        except Exception:
            continue
    return None


class TestRotuloSegmento(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = DASHBOARD.read_text(encoding="utf-8")
        m = re.search(r"function rotularSegmento\([\s\S]*?\n\}", cls.src)
        if not m:
            raise unittest.SkipTest("rotularSegmento não encontrada no dashboard")
        cls.fn = m.group(0)

    def _rodar(self, casos):
        node = achar_node()
        if node is None:
            self.skipTest("node não disponível")
        linhas = "const casos = [\n"
        for st, sd, of, esperado in casos:
            linhas += f"  [{st!r}, {sd}, {of}, {esperado!r}],\n".replace("'", '"')
        linhas += "];"
        harness = self.fn + "\n" + linhas + """
let falhas = 0;
for (const [st, sd, of, esperado] of casos) {
  const got = rotularSegmento(st, sd, of);
  if (got !== esperado) {
    console.error('FALHA', st, sd, of, 'esperado:', esperado, 'obtido:', got);
    falhas++;
  }
}
if (falhas) process.exit(1);
console.log('ok, ' + casos.length + ' casos');
"""
        with tempfile.TemporaryDirectory() as tmp:
            js = pathlib.Path(tmp) / "teste.js"
            js.write_text(harness, encoding="utf-8")
            r = subprocess.run([node, str(js)], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_estados_normal_e_final(self):
        self._rodar([
            ("AGUARDO", 1, 8, "Segmento 1 de 8"),
            ("RETA", 2, 3, "Segmento 2 de 3"),
            ("PIVO", 16, 16, "Segmento 16 de 16"),
            ("CONCLUIDO", 9, 8, "Concluído"),
            ("EMERGENCIA", 9, 8, "Interrompido"),
            ("FALHA", 9, 8, "Interrompido"),
        ])

    def test_handle_usa_a_funcao(self):
        self.assertIn("rotularSegmento(d.st, d.sd, d.of)", self.src,
                      "handle deve usar o rótulo testado, não a lógica embutida")


class TestParseMissao(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = DASHBOARD.read_text(encoding="utf-8")
        m = re.search(r"function parseMissaoTexto\([\s\S]*?\n\}", cls.src)
        if not m:
            raise unittest.SkipTest("parseMissaoTexto não encontrada no dashboard")
        cls.fn = m.group(0)

    def _rodar(self, expressao):
        node = achar_node()
        if node is None:
            self.skipTest("node não disponível")
        harness = self.fn + "\nconst r = (" + expressao + ");\n" + \
            "console.log(JSON.stringify(r));\n"
        with tempfile.TemporaryDirectory() as tmp:
            js = pathlib.Path(tmp) / "teste.js"
            js.write_text(harness, encoding="utf-8")
            r = subprocess.run([node, str(js)], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            import json
            return json.loads(r.stdout)

    def test_valido_com_sinais_e_comentarios(self):
        r = self._rodar("parseMissaoTexto('# quadrado\\nR 500\\nP 90\\n// ré\\nR -500\\nP -90')")
        self.assertTrue(r["ok"])
        self.assertEqual(len(r["segments"]), 4)
        self.assertEqual(r["segments"][0], {"tipo": "r", "valor": 500.0, "sentido": 1})
        self.assertEqual(r["segments"][2], {"tipo": "r", "valor": 500.0, "sentido": -1})
        self.assertEqual(r["segments"][3], {"tipo": "p", "valor": 90.0, "sentido": -1})

    def test_rejeita_invalido_limites_e_17_segmentos(self):
        casos = [
            "parseMissaoTexto('')",
            "parseMissaoTexto('R 49')",
            "parseMissaoTexto('P 0')",
            "parseMissaoTexto('X 500')",
            "parseMissaoTexto('R 500 1')",
            "parseMissaoTexto(Array(17).fill('R 500').join('\\n'))",
        ]
        for expr in casos:
            with self.subTest(expr=expr):
                self.assertFalse(self._rodar(expr)["ok"])


class TestWaypointsEMapas(unittest.TestCase):
    """Compilação de waypoints em segmentos R/P e regras dos dois mapas."""

    @classmethod
    def setUpClass(cls):
        cls.src = DASHBOARD.read_text(encoding="utf-8")
        partes = []
        for nome in ("normalizarRumo", "normalizarAngulo180", "compilarWaypoints"):
            m = re.search(r"function " + nome + r"\([\s\S]*?\n\}", cls.src)
            if not m:
                raise unittest.SkipTest(nome + " nao encontrada no dashboard")
            partes.append(m.group(0))
        cls.fn = "\n".join(partes)

    def _rodar(self, expressao):
        node = achar_node()
        if node is None:
            self.skipTest("node nao disponivel")
        harness = (self.fn + "\nconst r = (" + expressao + ");\n"
                   "console.log(JSON.stringify(r));\n")
        with tempfile.TemporaryDirectory() as tmp:
            js = pathlib.Path(tmp) / "teste.js"
            js.write_text(harness, encoding="utf-8")
            r = subprocess.run([node, str(js)], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            import json
            return json.loads(r.stdout)

    def test_reta_reta_sem_giro_para_o_norte(self):
        r = self._rodar("compilarWaypoints([{x:0,y:500}], false)")
        self.assertTrue(r["ok"])
        self.assertEqual(r["segments"], [
            {"tipo": "r", "valor": 500, "sentido": 1},
        ])

    def test_giro_usa_menor_arco_e_sentido_do_firmware(self):
        # Leste a partir do norte = giro horario de 90 graus -> sentido -1.
        leste = self._rodar("compilarWaypoints([{x:500,y:0}], false)")
        self.assertTrue(leste["ok"])
        self.assertEqual(leste["segments"], [
            {"tipo": "p", "valor": 90, "sentido": -1},
            {"tipo": "r", "valor": 500, "sentido": 1},
        ])
        # Oeste a partir do norte = giro anti-horario de 90 graus -> sentido +1.
        oeste = self._rodar("compilarWaypoints([{x:-500,y:0}], false)")
        self.assertTrue(oeste["ok"])
        self.assertEqual(oeste["segments"], [
            {"tipo": "p", "valor": 90, "sentido": 1},
            {"tipo": "r", "valor": 500, "sentido": 1},
        ])

    def test_dois_waypoints_e_pivo_final(self):
        r = self._rodar(
            "compilarWaypoints([{x:0,y:500},{x:-500,y:500}], false)")
        self.assertTrue(r["ok"])
        self.assertEqual(r["segments"], [
            {"tipo": "r", "valor": 500, "sentido": 1},
            {"tipo": "p", "valor": 90, "sentido": 1},
            {"tipo": "r", "valor": 500, "sentido": 1},
        ])
        # Waypoint a leste + pivo final para voltar ao rumo +Y (norte).
        pf = self._rodar("compilarWaypoints([{x:500,y:0}], true)")
        self.assertTrue(pf["ok"])
        self.assertEqual(pf["segments"], [
            {"tipo": "p", "valor": 90, "sentido": -1},
            {"tipo": "r", "valor": 500, "sentido": 1},
            {"tipo": "p", "valor": 90, "sentido": 1},
        ])

    def test_rejeita_reta_curta_duplicado_e_mais_de_16_segmentos(self):
        self.assertFalse(self._rodar(
            "compilarWaypoints([{x:40,y:0}], false)")["ok"])
        self.assertFalse(self._rodar(
            "compilarWaypoints([{x:0,y:0}], false)")["ok"])
        # Nove waypoints em zigue-zague = 18 segmentos (2 por waypoint).
        expr = ("compilarWaypoints(Array.from({length:9}, (_,i) => "
                "({x:(i%2 ? -300 : 300), y:300})), false)")
        r = self._rodar(expr)
        self.assertFalse(r["ok"])
        self.assertIn("16", r["erro"])

    def test_presets_cabem_na_janela_e_quadrado_preserva_fechar_360(self):
        node = achar_node()
        if node is None:
            self.skipTest("node nao disponivel")
        nomes = ("normalizarRumo", "missaoPadraoJS", "segsDePares",
                 "gerarCaminhoIdeal")
        partes = []
        for nome in nomes:
            m = re.search(r"function " + nome + r"\([\s\S]*?\n\}", self.src)
            if not m:
                self.fail("funcao " + nome + " ausente")
            partes.append(m.group(0))
        m = re.search(r"const PRESETS = \[[\s\S]*?\n\];", self.src)
        if not m:
            self.fail("PRESETS ausente")
        harness = "\n".join(partes) + "\n" + m.group(0) + """
const out = PRESETS.map(p => {
  const pts = gerarCaminhoIdeal({n:p.seg.length, seg:p.seg}, 500, 0, 0);
  let minX=Infinity,maxX=-Infinity,minY=Infinity,maxY=-Infinity;
  for (const q of pts) {
    minX=Math.min(minX,q.x); maxX=Math.max(maxX,q.x);
    minY=Math.min(minY,q.y); maxY=Math.max(maxY,q.y);
  }
  const ultimo = p.seg[p.seg.length-1];
  return {id:p.id, n:p.seg.length, minX, maxX, minY, maxY,
          flagFinal: ultimo.flags || 0};
});
console.log(JSON.stringify(out));
"""
        with tempfile.TemporaryDirectory() as tmp:
            js = pathlib.Path(tmp) / "teste.js"
            js.write_text(harness, encoding="utf-8")
            r = subprocess.run([node, str(js)], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            import json
            dados = json.loads(r.stdout)
        self.assertEqual(len(dados), 5)
        for p in dados:
            self.assertGreaterEqual(p["n"], 1)
            self.assertLessEqual(p["n"], 16)
            self.assertGreaterEqual(p["minX"], -0.5, p["id"])
            self.assertLessEqual(p["maxX"], 500.5, p["id"])
            self.assertGreaterEqual(p["minY"], -0.5, p["id"])
            self.assertLessEqual(p["maxY"], 500.5, p["id"])
            if p["id"] == "quadrado":
                self.assertEqual(p["flagFinal"], 1)
            else:
                self.assertEqual(p["flagFinal"], 0, p["id"])

    def test_dashboard_tem_dois_mapas_starts_e_controles(self):
        js = re.search(r"<script>(.*?)</script>", self.src, re.S).group(1)
        for trecho in (
                'id="cMapPre"', 'id="cMapUser"', 'id="cardMapPre"',
                'id="cardMapUser"', 'id="presetSel"', 'id="btnStartPre"',
                'id="btnStartUser"', 'id="chkPivoFinal"', 'id="fileMissao"',
                'id="missaoStatus"'):
            self.assertIn(trecho, self.src, "dashboard sem " + trecho)
        self.assertEqual(self.src.count("sendCmd('stop')"), 1)
        self.assertIn('class="btn start" id="btnStartPre"', self.src)
        self.assertIn('class="btn start" id="btnStartUser"', self.src)
        self.assertIn('class="btn stop" id="btnStop"', self.src)
        # Apenas o mapa ativo desenha rastro e robot.
        self.assertIn("const ativo = (mapaAtivo === tipo);", js)
        self.assertIn("if (ativo) {", js)
        self.assertIn("classList.toggle('inativo'", js)
        # Diagnostico nao desenha o ideal da missao no mapa ativo.
        self.assertIn("const mostrarIdeal = !(ativo && modoDiagnostico);", js)
        # Waypoints: clique na area +-500 mm e envio com ACK em sequencia.
        self.assertIn("Math.abs(x) > 500", js)
        self.assertIn("Math.abs(y) > 500", js)
        self.assertIn("function importarArquivoMissao", js)
        self.assertIn("readAsText", js)
        self.assertIn("function enviarSequencia", js)
        self.assertIn("function enviarProximoSeq", js)
        self.assertIn("ACK_TIMEOUT_MS", js)
        self.assertIn("['missao_default', 'missao_run']", js)
        self.assertIn("function comandosDaMissao", js)


if __name__ == "__main__":
    unittest.main()