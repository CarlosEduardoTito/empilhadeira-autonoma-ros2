#!/usr/bin/env python3
"""Estresse do encaixe: erro lateral proposital de 17-20 cm antes de pegar e de guardar (maior que a tolerancia
do Nav2), registrando o rumo maximo e quando a linha congela. Uso: com sim.launch.py rodando -> python3 eval_stress.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import docking as dk  # noqa: E402
import eval_docking as ed  # noqa: E402

ed.SCENARIOS = [('pallet_6', 'row3_f0_b2_s1'), ('pallet_4', 'rackM_f1_b1_s0')]   # salao e estante dupla
ed.ERRORS = [(0.0, 0.0, 0.17), (0.0, 0.0, -0.17), (0.20, -3.0, 0.20), (-0.20, 3.0, -0.20)]   # guardar e pegar fora da linha

_orig = dk.Docker.follow


def follow(self, marker_id, mode):
    r = _orig(self, marker_id, mode)
    fz = r['congelou_falta']
    seen = sum(row[5] for row in r['log'])
    print(f"    [{mode}] comecou a {r['start']:.2f} m | rumo max {r['rumo_max']:.0f} graus | linha congelou faltando "
          f"{('%.2f m' % fz) if fz is not None else '-'} | deteccoes durante o seguimento {seen}", flush=True)
    return r


dk.Docker.follow = follow
ed.main()
