#!/bin/bash
cd /home/ubop/forzadash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python3 telemetry_server.py