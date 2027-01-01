#!/usr/bin/env python3
"""gateway_espnow.py — Ponte ESP-NOW (gateway ESP32) <-> PC

Conecta à porta serial do gateway ESP32 (gravado com gateway_espnow.ino) e:
  - encaminha telemetria recebida ("TELEM:{json}") para o stdout e para CSV;
  - reconhece o dump do gravador remoto ("REC,...", "SEG,..." e marcadores),
    salvando-o em arquivo separado para replay;
  - aceita comandos do PC e os envia ao robô no formato "CMD:<payload>".

Uso:
    python gateway_espnow.py [--port COM9] [--baud 115200] [--csv saida.csv]

Comandos aceitos no stdin:
    start | stop | pause | reset | dump
    reta | retare | pivo | pivo360 | pivo360r | vbat <tensao>
    missao_default | missao_limpar | missao_run | missao_get
    missao_add <r|p> <valor> [sentido]
    sair

O dump é salvo em "<csv>_dump.txt" (ex.: telemetria_espnow_dump.txt), no mesmo
formato produzido pelo logger WebSocket, pronto para `robo_ws_logger.py --replay`.

Exemplo:
    python gateway_espnow.py --port COM9 --csv telemetria.csv

Dependências:
    pip install pyserial
"""

import argparse
import csv
import pathlib
import sys
import threading

try:
    import serial
except ImportError:
    print("[ERRO] pyserial não instalado. Rode: pip install pyserial")
    sys.exit(1)


CABECALHO_CSV = [
    "timestamp_ms", "estado", "lado", "total_lados", "yaw_deg", "yaw_abs_deg",
    "yaw_odom_deg", "diverg_deg", "gyro_bias_dps",
    "rpm_esq", "rpm_dir", "ticks_esq", "ticks_dir", "ticks_alvo",
    "pwm_esq_us", "pwm_dir_us", "rpm_alvo",
]

COMANDOS_SIMPLES = {
    "start", "stop", "pause", "reset", "dump",
    "reta", "retare", "pivo", "pivo360", "pivo360r",
    "missao_default", "missao_limpar", "missao_run", "missao_get",
}


def eh_linha_de_dump(payload: str) -> bool:
    """Linhas do dump remoto (não são JSON de telemetria)."""
    return (
        payload.startswith("REC,")
        or payload.startswith("SEG,")
        or payload.startswith("[SEG]")
        or payload.startswith("[REC]")
        or payload.startswith("ts_ms,")
    )


class GatewayPonte:
    def __init__(self, porta: str, baud: int, csv_path: pathlib.Path | None):
        self.porta = porta
        self.baud = baud
        self.csv_path = csv_path
        self.dump_path = (
            csv_path.with_name(csv_path.stem + "_dump.txt")
            if csv_path is not None else None
        )
        self._csv_file = None
        self._csv_writer = None
        self._dump_file = None
        self._parar = False

    def _abrir_csv(self):
        if self.csv_path is None:
            return
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        self._csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self._csv_writer = csv.writer(self._csv_file)
        self._csv_writer.writerow(CABECALHO_CSV)
        print(f"[csv] {self.csv_path}")

    def _gravar_csv(self, dados: dict):
        if self._csv_writer is None or self._csv_file is None:
            return
        self._csv_writer.writerow([
            dados.get("ts", ""), dados.get("st", ""), dados.get("sd", ""),
            dados.get("of", ""), dados.get("yaw", ""), dados.get("yawAbs", ""),
            dados.get("yawOdom", ""), dados.get("diverg", ""), dados.get("gyroBias", ""),
            dados.get("r1", ""),
            dados.get("r2", ""), dados.get("t1", ""), dados.get("t2", ""),
            dados.get("tg", ""), dados.get("w1", ""), dados.get("w2", ""),
            dados.get("rt", ""),
        ])
        self._csv_file.flush()

    def _gravar_dump(self, linha: str):
        if self.dump_path is None:
            return
        if self._dump_file is None:
            self.dump_path.parent.mkdir(parents=True, exist_ok=True)
            self._dump_file = open(self.dump_path, "w", encoding="utf-8")
            print(f"[dump] {self.dump_path}")
        self._dump_file.write(linha + "\n")
        if linha.startswith("[REC] Dump concluido"):
            self._dump_file.flush()

    def _enviar_comando(self, ser: serial.Serial, cmd: str):
        linha = f"CMD:{cmd}\n".encode()
        ser.write(linha)
        ser.flush()
        print(f"[pc->robo] {cmd}")

    @staticmethod
    def _comando_valido(cmd: str) -> bool:
        return (
            cmd in COMANDOS_SIMPLES
            or cmd.startswith("vbat ")
            or cmd.startswith("missao_add ")
        )

    def _teclado(self, ser_holder: dict):
        """Lê comandos do stdin em thread separada."""
        while not self._parar:
            try:
                linha = sys.stdin.readline()
            except (KeyboardInterrupt, EOFError):
                break
            if not linha:
                break
            cmd = linha.strip()
            if not cmd:
                continue
            if self._comando_valido(cmd):
                ser = ser_holder.get("ser")
                if ser is not None and ser.is_open:
                    self._enviar_comando(ser, cmd)
                else:
                    print("[aviso] serial não conectada; comando ignorado")
            elif cmd in ("sair", "exit", "quit"):
                print("[fim] encerrando...")
                self._parar = True
                break
            else:
                print(f"[ignorado] comando desconhecido: {cmd!r}")

    def executar(self):
        self._abrir_csv()
        print(f"[serial] conectando a {self.porta} @ {self.baud}")
        try:
            ser = serial.Serial(self.porta, self.baud, timeout=1)
        except serial.SerialException as e:
            print(f"[ERRO] não foi possível abrir {self.porta}: {e}")
            return 1

        ser_holder = {"ser": ser}
        t = threading.Thread(target=self._teclado, args=(ser_holder,), daemon=True)
        t.start()

        print("[pronto] comandos: start | stop | pause | reset | dump | sair")
        try:
            while not self._parar:
                try:
                    linha = ser.readline()
                except serial.SerialException as e:
                    print(f"[ERRO] serial: {e}")
                    break
                if not linha:
                    continue
                texto = linha.decode("utf-8", errors="replace").strip()
                if not texto:
                    continue

                if texto.startswith("TELEM:"):
                    payload = texto[len("TELEM:"):]
                    # Uma única impressão: o processamento não reimprime.
                    print(f"[robo] {payload}")
                    self._processar_telem(payload)
                elif texto.startswith("MAC:"):
                    print(f"[gateway] {texto}")
                elif texto.startswith("DBG:"):
                    print(f"[gateway] {texto}")
                else:
                    print(f"[serial] {texto}")
        except KeyboardInterrupt:
            print("\n[fim] interrompido")
        finally:
            self._parar = True
            ser.close()
            if self._csv_file and not self._csv_file.closed:
                self._csv_file.flush()
                self._csv_file.close()
            if self._dump_file and not self._dump_file.closed:
                self._dump_file.flush()
                self._dump_file.close()
        return 0

    def _processar_telem(self, payload: str):
        import json
        # O gateway prefixa TODO payload com "TELEM:", inclusive as linhas do
        # dump do gravador ("REC,...", "SEG,...") e seus marcadores.
        if eh_linha_de_dump(payload):
            self._gravar_dump(payload)
            return
        if payload.startswith("ACK:"):
            print(f"[robo] {payload}")
            return
        try:
            dados = json.loads(payload)
        except json.JSONDecodeError:
            print(f"[aviso] TELEM inválido: {payload[:80]}")
            return
        if isinstance(dados, dict) and dados.get("m") == "missao":
            print(f"[missao] {payload}")
            return
        self._gravar_csv(dados)


def main():
    p = argparse.ArgumentParser(description="Ponte ESP-NOW: gateway ESP32 <-> PC")
    p.add_argument("--port", default="COM9", help="Porta serial do gateway (padrão: COM9)")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--csv", default="telemetria_espnow.csv", help="CSV de saída")
    args = p.parse_args()

    csv_path = pathlib.Path(args.csv) if args.csv else None
    ponte = GatewayPonte(args.port, args.baud, csv_path)
    sys.exit(ponte.executar())


if __name__ == "__main__":
    main()
