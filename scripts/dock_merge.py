#!/usr/bin/env python3
"""Junta os resultados de eval_docking rodado em partes (DOCK_JSON) e imprime o resumo unico.
Uso: python3 dock_merge.py parte1.json parte2.json ..."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_docking import summarize  # noqa: E402

rows = [r for p in sys.argv[1:] for r in json.load(open(p))]
summarize(rows)
