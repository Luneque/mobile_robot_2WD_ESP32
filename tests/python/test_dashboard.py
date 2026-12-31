#!/usr/bin/env python3
"""Teste do rótulo de segmento no dashboard (Etapa 4 do plano).

O dashboard embarcado é JavaScript; a lógica de exibição foi extraída para
`rotularSegmento()` para que seja testável sem flaschar o robô. O teste
extrai a função do header e a executa com Node (se houver); sem Node, pula.

Rode com:
    python -m unittest discover -s tests/python -v
"""
import pathlib
import re
import shutil
import subprocess
import tempfile
import unittest

RAIZ = pathlib.Path(__file__).resolve().parents[2]
DASHBOARD = RAIZ / "firmware_robo2wd_v5" / "wifi_telemetry.h"


class TestRotuloSegmento(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = DASHBOARD.read_text(encoding="utf-8")
        m = re.search(r"function rotularSegmento\([\s\S]*?\n\}", cls.src)
        if not m:
            raise unittest.SkipTest("rotularSegmento não encontrada no dashboard")
        cls.fn = m.group(0)

    def _rodar(self, casos):
        if shutil.which("node") is None:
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
            r = subprocess.run(["node", str(js)], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_estados_normal_e_final(self):
        self._rodar([
            ("AGUARDO", 1, 4, "Lado 1 de 4"),
            ("RETA", 2, 4, "Lado 2 de 4"),
            ("PIVO", 4, 4, "Lado 4 de 4"),
            ("CONCLUIDO", 5, 4, "Concluído"),
            ("EMERGENCIA", 5, 4, "Interrompido"),
            ("FALHA", 5, 4, "Interrompido"),
        ])

    def test_handle_usa_a_funcao(self):
        self.assertIn("rotularSegmento(d.st, d.sd, d.of)", self.src,
                      "handle deve usar o rótulo testado, não a lógica embutida")


if __name__ == "__main__":
    unittest.main()