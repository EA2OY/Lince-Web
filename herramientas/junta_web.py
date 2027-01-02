# SPDX-License-Identifier: GPL-3.0-only
"""Junta la página (index.html, ingles.js y extra.js) en una sola pieza y la comprime, para que la placa la mande de una vez.
Lo llama main/CMakeLists.txt. Uso: junta_web.py CARPETA_WEB CARPETA_SALIDA"""
import gzip, sys
from pathlib import Path
web, sal = Path(sys.argv[1]), Path(sys.argv[2]); sal.mkdir(parents=True, exist_ok=True)
def lee(n): return (web / n).read_text(encoding="utf-8")
pag = lee("index.html")
for n in ("ingles.js", "extra.js"):
    marca, js = f'<script src="/{n}"></script>', lee(n)
    if pag.count(marca) != 1: sys.exit(f"index.html no lleva una vez {marca}")
    if "</script" in js: sys.exit(f"{n} lleva </script: no se puede meter en la página")
    pag = pag.replace(marca, "<script>\n" + js + "\n</script>")
for n, t in (("index.html.gz", pag), ("panel.html.gz", lee("panel.html"))):
    b = gzip.compress(t.encode("utf-8"), 9, mtime=0); f = sal / n
    if not f.exists() or f.read_bytes() != b: f.write_bytes(b)          # si no cambia, no se recompila nada
