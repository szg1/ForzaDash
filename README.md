# Forza Motorsport 7 Telemetry Dashboard

1. Install dependencies:
   ```bash
   pip install -r requirements.txt
   ```
2. Start the receiver (UDP defaults to 5606, HTTP to 8000):
   ```bash
   python3 telemetry_server.py
   ```
3. In Forza Motorsport 7 enable Data Out and point it to the machine running this script.
4. Open the dashboard at http://localhost:8000 to view speed, G-force, tire slip/wear estimates, and suspension info.

Environment variables `FORZA_UDP_PORT`, `FORZA_HTTP_HOST`, and `FORZA_HTTP_PORT` can override defaults. Pass the same values via the CLI flags `--udp-port`, `--host`, and `--port` if desired. Ensure the UDP port matches the “Data Out Port” you set inside Forza (5606 is the in-game default).

## Game configuration tips

- `Options → HUD → Data Out`: turn *On*, set the IP to your Mac’s LAN address, and keep the port in sync with `--udp-port`.
- Packet format can be `Sled` or `Car Dash`; the server auto-detects both and the header shows which packets are being parsed. `Car Dash` exposes extra values such as tire wear and temperatures, so choose it if you want those metrics on the dashboard.
- Telemetry only flows once you’re on track. Staying in menus will keep the dashboard in the “Waiting for telemetry…” state.
- macOS Firewall must allow incoming UDP on the selected port; either allow `/usr/bin/python3` when prompted or add a rule manually.

When telemetry is flowing you’ll see log lines like `DASH sample from 192.168.0.42:5606 — speed 140.3 km/h, RPM 6123` in the terminal. If the game shows packets sent but you don’t see those logs:

1. Double-check the Xbox and Mac are on the same LAN/VLAN and that the IP wasn’t changed by DHCP.
2. Verify nothing else is bound to that UDP port (`lsof -iUDP:5606` should show only this script).
3. Try temporarily switching the packet format between `Car Dash` and `Sled`; both work, but the switch forces Forza to restart the stream.
