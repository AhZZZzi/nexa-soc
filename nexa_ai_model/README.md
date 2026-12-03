<!--
------------------------------------------------------------------------------
  NEXA-SoC | UAV AI System-on-Chip
------------------------------------------------------------------------------
  File        : README.md
  Module      : -
  Description : Overview of the AI part of NEXA-SoC.
  Version     : 1.1
  Notes       : - Keep this file in English.
------------------------------------------------------------------------------
-->
# nexa_ai_model

AI part of NEXA-SoC. Standalone: it does not read or write files in other folders.

## Contents
| Path | Purpose |
|---|---|
| `npu/nexa_npu_ref.py` | Model of the NPU arithmetic (not yet compared with RTL) |
| `marker/make_markers.py` | Generates markers to print |
| `requirements.txt` | Python packages |

Not there yet: data collection, training, weight export.

## How to run (WSL / Linux, Python 3)
    cd nexa_ai_model
    python3 -m venv .venv
    source .venv/bin/activate
    pip install -r requirements.txt
    python npu/nexa_npu_ref.py
    python marker/make_markers.py

- The model script must end with `self-test: PASS`.
- Print the markers so the black edge is 40 cm and 8 cm (the 40 cm one needs A2 or larger).
