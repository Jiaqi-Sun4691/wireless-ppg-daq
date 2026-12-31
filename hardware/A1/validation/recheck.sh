#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
s=pcb/PPG-Node-A1
kicad-cli sch erc --severity-error --exit-code-violations -o validation/erc-errors.txt "$s.kicad_sch"
kicad-cli sch erc -o validation/erc.txt "$s.kicad_sch"
kicad-cli pcb drc --schematic-parity --refill-zones --exit-code-violations -o validation/drc.txt "$s.kicad_pcb"
python3 validation/check_mesh.py
python3 -B power/test_budget.py
python3 power/budget.py
python3 validation/check_parts.py
