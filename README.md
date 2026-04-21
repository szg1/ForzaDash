# Forza Motorsport 7 Telemetry Dashboard

A Python-based telemetry receiver and web dashboard for Forza Motorsport 7.
This application listens for UDP telemetry packets from the game, decodes them, and presents a comprehensive, real-time web dashboard displaying telemetry data.

## Features

- **Live Speed & RPM:** Real-time visualization of your vehicle's speed and engine RPM.
- **G-Forces:** Total, X, Y, and Z axes G-force monitoring.
- **Tire Telemetry:** Detailed map showing tire wear, slip ratio, temperature, and surface rumble.
- **Driver Inputs:** Live indicators for throttle, brake, clutch, handbrake, and steering angle.
- **Powertrain & Car Details:** Power, torque, boost, fuel levels, drivetrain type, and performance index.
- **Race & Lap Timing:** Current, last, and best lap times, track position, and race distance.
- **Support for multiple packet formats:** Auto-detects both `Sled` and `Car Dash` packet formats.

## Prerequisites

- Python 3.8+
- Flask (`pip install Flask>=2.3`)

## Installation

1. Clone or download this repository.
2. Navigate to the project directory.
3. Install the required dependencies:
   ```bash
   pip install -r src/requirements.txt
   ```

## Usage

Start the receiver and dashboard server. By default, it listens for UDP packets on port 5606 and serves the HTTP dashboard on port 8000.

```bash
python3 src/telemetry_server.py
```

You can optionally configure the host and ports via command-line arguments or environment variables:
- `--host` (or `FORZA_HTTP_HOST`)
- `--port` (or `FORZA_HTTP_PORT`)
- `--udp-port` (or `FORZA_UDP_PORT`)

Once the server is running, open your web browser and navigate to:
[http://localhost:8000](http://localhost:8000)

## Game Configuration

To enable telemetry output in Forza Motorsport 7:

1. Go to **Options → HUD → Data Out**.
2. Set **Data Out** to **On**.
3. Set the **IP Address** to the LAN address of the machine running this dashboard.
4. Set the **Port** to match the dashboard's UDP port (default is `5606`).
5. Choose your preferred packet format (either `Sled` or `Car Dash`).
   *Note: The server auto-detects both formats. However, `Car Dash` exposes extra metrics such as tire wear and temperatures, so it is recommended if you want those details on the dashboard.*

## Troubleshooting

- **No telemetry flowing?** Telemetry only flows once you are on track. Remaining in menus will keep the dashboard in a "Waiting for telemetry..." state.
- **Packets sent but not received?**
  - Ensure your Xbox/PC and the machine running the dashboard are on the same local network.
  - Check your firewall to make sure it allows incoming UDP connections on the selected port (e.g., `5606`).
  - Verify that no other application is bound to that UDP port (`lsof -iUDP:5606`).
  - Try temporarily switching the packet format in-game between `Car Dash` and `Sled` to force a restart of the telemetry stream.
