#!/usr/bin/env python3
"""Registro e resumo do A/B de perfis de velocidade (M3).

Um CSV tem uma linha por execução: braço (0 = trapezoidal/atual, 1 =
S-curve), par (ordem alternada A-B-A-B), tipo (reta/pivô) e as métricas
medidas. A ferramenta não decide o resultado; ela organiza os dados, faz
o pareamento por par e mostra a dispersão para a decisão ser tomada com
ela em mãos.

Exemplos:
    python3 ferramentas/ab_perfis.py init dados/ab_perfis.csv
    python3 ferramentas/ab_perfis.py add dados/ab_perfis.csv --pair 1 --arm 0 \
        --type reta --target 500 --battery 8.10 --time 3.70 --error 12 \
        --rpm 60 --div 1.4 --dump dump_001.txt
    python3 ferramentas/ab_perfis.py resumo dados/ab_perfis.csv

Somente biblioteca padrão. O caminho padrão é dados/ab_perfis.csv.
"""

import argparse
import csv
import os
import statistics
import sys

COLUNAS = [
    "run", "pair", "arm", "type", "target", "battery_v", "time_s",
    "final_error_mm", "pivot_deg", "peak_rpm", "imu_odom_div_deg",
    "dump", "notes",
]

NUMERICAS = [
    "target", "battery_v", "time_s", "final_error_mm", "pivot_deg",
    "peak_rpm", "imu_odom_div_deg",
]

# No pareamento, target e bateria ficam nas estatísticas por braço;
# a tabela de diferenças mostra só as métricas de desempenho.
PAR_METRICAS = [c for c in NUMERICAS if c not in ("target", "battery_v")]


def _floats(valores):
    out = {}
    for c, v in valores.items():
        if c in NUMERICAS:
            out[c] = float(v) if v not in (None, "") else None
        else:
            out[c] = v
    return out


def init(caminho):
    os.makedirs(os.path.dirname(caminho) or ".", exist_ok=True)
    if os.path.exists(caminho):
        print(f"arquivo já existe: {caminho} (não sobrescreve)")
        return 1
    with open(caminho, "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerow(COLUNAS)
    print(f"cabeçalho criado: {caminho}")
    return 0


def _proximo_run(caminho):
    if not os.path.exists(caminho):
        return 1
    ultimo = 0
    with open(caminho, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                ultimo = max(ultimo, int(row.get("run") or 0))
            except ValueError:
                pass
    return ultimo + 1


def add(caminho, args):
    if not os.path.exists(caminho):
        init(caminho)
    linha = {c: "" for c in COLUNAS}
    linha["run"] = str(_proximo_run(caminho))
    linha["pair"] = str(args.pair)
    linha["arm"] = str(args.arm)
    linha["type"] = args.type
    linha["target"] = str(args.target)
    for origem, destino in (
        ("battery", "battery_v"), ("time", "time_s"), ("error", "final_error_mm"),
        ("pivot", "pivot_deg"), ("rpm", "peak_rpm"), ("div", "imu_odom_div_deg"),
    ):
        valor = getattr(args, origem, None)
        if valor is not None:
            linha[destino] = str(valor)
    if args.dump:
        linha["dump"] = args.dump
    if args.notas:
        linha["notes"] = args.notas

    with open(caminho, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=COLUNAS)
        if f.tell() == 0:
            writer.writeheader()
        writer.writerow(linha)
    print(f"registrado: par {args.pair}, braço {args.arm}, {args.type} {args.target}")
    return 0


def _lero(caminho):
    with open(caminho, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _stats(valores):
    vals = [v for v in valores if isinstance(v, (int, float))]
    if not vals:
        return None
    return {
        "n": len(vals),
        "mediana": statistics.median(vals),
        "media": statistics.fmean(vals),
        "desvio": statistics.stdev(vals) if len(vals) > 1 else 0.0,
        "min": min(vals),
        "max": max(vals),
    }


def resumo(caminho):
    if not os.path.exists(caminho):
        print(f"arquivo não encontrado: {caminho}")
        return 1
    linhas = []
    for row in _lero(caminho):
        if not row.get("pair"):
            continue
        item = _floats(row)
        item["_raw"] = row
        linhas.append(item)

    if not linhas:
        print("nenhuma execução registrada")
        return 1

    print(f"arquivo: {caminho}  ({len(linhas)} execuções)")
    for tipo in ("reta", "pivo"):
        subset = [r for r in linhas if r["_raw"]["type"] == tipo]
        if not subset:
            continue
        print(f"\n== {tipo} alvo {subset[0]['target']:g} ==")
        for braço in (0, 1):
            execs = [r for r in subset if r["_raw"]["arm"] == str(braço)]
            if not execs:
                continue
            print(f" braço {braço}: n={len(execs)}")
            for coluna in NUMERICAS:
                st = _stats([r[coluna] for r in execs])
                if st and st["n"]:
                    print(f"   {coluna:18s} n={st['n']:2d} mediana={st['mediana']:8.2f} "
                          f"media={st['media']:8.2f} desvio={st['desvio']:6.2f} "
                          f"[{st['min']:.2f}, {st['max']:.2f}]")

    # Pareamento por par (ordem alternada A-B-A-B).
    pares = {}
    for r in linhas:
        pares.setdefault(int(r["pair"]), {})[int(r["arm"])] = r

    print("\n== pareamento por par (diferença braço 1 - braço 0) ==")
    print(f"{'par':>3} {'braço 0':>6} {'braço 1':>6} " +
          " ".join(f"{c:>10}" for c in PAR_METRICAS if any(c in p for p in pares.values())))
    completos = 0
    for par in sorted(pares):
        arms = pares[par]
        if 0 in arms and 1 in arms:
            completos += 1
        a0 = arms.get(0, {}).get("_raw", {})
        a1 = arms.get(1, {}).get("_raw", {})
        campos = []
        for coluna in PAR_METRICAS:
            v0 = arms.get(0, {}).get(coluna)
            v1 = arms.get(1, {}).get(coluna)
            campos.append(f"{v1 - v0:10.2f}" if (v0 is not None and v1 is not None) else f"{'-':>10}")
        print(f"{par:>3} {a0.get('arm', '-'):>6} {a1.get('arm', '-'):>6} " + " ".join(campos))

    print(f"\npares completos: {completos}/{len(pares)}")
    if len(pares) < 5:
        print("AVISO: menos de 5 pares — abaixo do plano (N=5 por braço).")

    # Critérios propostos, apenas como informação (a decisão é humana).
    pivos = [r for r in linhas if r["_raw"]["type"] == "pivo" and r["pivot_deg"] is not None]
    if pivos:
        m0 = statistics.median([r["pivot_deg"] for r in pivos if r["_raw"]["arm"] == "0"])
        m1 = statistics.median([r["pivot_deg"] for r in pivos if r["_raw"]["arm"] == "1"])
        print(f"\ncritério pivô: mediana real {m0:.2f}° (braço 0) vs {m1:.2f}° (braço 1); "
              f"alvo do plano é < 1,5°")
    retas = [r for r in linhas if r["_raw"]["type"] == "reta"]
    if retas:
        for coluna, limite in (("time_s", 1.03), ("final_error_mm", 1.05)):
            vals0 = [r[coluna] for r in retas if r["_raw"]["arm"] == "0" and r[coluna] is not None]
            vals1 = [r[coluna] for r in retas if r["_raw"]["arm"] == "1" and r[coluna] is not None]
            if vals0 and vals1:
                m0, m1 = statistics.median(vals0), statistics.median(vals1)
                ratio = m1 / m0 if m0 else float("inf")
                print(f"critério reta {coluna}: {m0:.2f} → {m1:.2f} ({ratio:.3f}×); "
                      f"limite proposto {'1,03×' if coluna == 'time_s' else '1,05×'}")
    return 0


def main():
    parser = argparse.ArgumentParser(description="Registro/resumo do A/B de perfis (M3)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_init = sub.add_parser("init", help="cria o CSV com o cabeçalho")
    p_init.add_argument("csv", nargs="?", default="dados/ab_perfis.csv")

    p_add = sub.add_parser("add", help="registra uma execução")
    p_add.add_argument("csv", nargs="?", default="dados/ab_perfis.csv")
    p_add.add_argument("--pair", type=int, required=True)
    p_add.add_argument("--arm", type=int, required=True, choices=(0, 1))
    p_add.add_argument("--type", required=True, choices=("reta", "pivo"))
    p_add.add_argument("--target", type=float, required=True)
    p_add.add_argument("--battery", type=float)
    p_add.add_argument("--time", type=float)
    p_add.add_argument("--error", type=float)
    p_add.add_argument("--pivot", type=float)
    p_add.add_argument("--rpm", type=float)
    p_add.add_argument("--div", type=float)
    p_add.add_argument("--dump")
    p_add.add_argument("--notas")

    p_res = sub.add_parser("resumo", help="estatísticas por braço e pareamento")
    p_res.add_argument("csv", nargs="?", default="dados/ab_perfis.csv")

    args = parser.parse_args()
    if args.cmd == "init":
        return init(args.csv)
    if args.cmd == "add":
        return add(args.csv, args)
    return resumo(args.csv)


if __name__ == "__main__":
    sys.exit(main())