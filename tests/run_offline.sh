#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || { echo "项目正在编译" >&2; exit 1; }
export PYTHONPATH="$PWD/src/inlet_vision/src:$PWD/src/inlet_mission/src:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
python3 -m unittest discover -s tests -p 'test_*.py' -v
for script in *.sh scripts/*.sh tests/*.sh; do bash -n "$script"; done
python3 - <<'PY'
import ast
import xml.etree.ElementTree as ET
from pathlib import Path
for folder in ('src', 'tools', 'tests'):
    for f in Path(folder).rglob('*'):
        if f.suffix in ('.launch', '.xml', '.world', '.svg', '.dae', '.sdf', '.config'):
            ET.parse(str(f))
        if f.suffix == '.py':
            ast.parse(f.read_text(encoding='utf8'), str(f))
print("Shell, XML, SVG, Python syntax OK")
PY
