# IMU HTTP Server

Live web dashboard for an MPU6050 IMU. An Arduino sketch streams accelerometer,
gyroscope, orientation, and temperature readings over USB serial; a Flask server
relays them to the browser in real time (Server-Sent Events) and can export the
accumulated readings as JSON, CSV, or TXT reports.

## Architecture

```mermaid
flowchart LR
    MPU[MPU6050 sensor] -- I2C --> INO["MPU-Viewer.ino<br/>(calibration, filtering)"]
    INO -- "USB serial @ 115200<br/>text blocks ending in ---" --> SRV["Sensor_imu_server.py<br/>(Flask)"]
    SRV -- "GET /stream (SSE)" --> WEB["templates/Sensor_imu_server.html<br/>(dashboard + three.js 3D view)"]
    WEB -- "POST /send_command" --> SRV
    SRV -- "imu:on / imu:off" --> INO
    WEB -- "POST /save_report" --> SRV
    SRV --> RPT["ReportGenerator.py<br/>JSON / CSV / TXT files"]
```

- **`MPU-Viewer.ino`** reads the MPU6050 through the Adafruit library (values
  arrive already scaled to m/s², rad/s, and °C), applies EEPROM-stored
  calibration offsets, a 5-sample moving average, and a complementary filter
  for roll/pitch, then prints one reading block every ~700 ms.
- **`Sensor_imu_server.py`** opens the serial port when a browser connects to
  `/stream`, forwards every raw line to the browser, parses complete blocks
  into structured readings (kept in memory, capped at 10 000), and reconnects
  automatically if the serial link drops.
- **`templates/Sensor_imu_server.html`** shows live values, a scrolling serial
  log, a link-status (Live / Stale / Disconnected) indicator, a three.js 3D
  orientation view, and buttons for report export and IMU on/off commands.
- **`ReportGenerator.py`** writes the accumulated readings to uniquely named
  JSON/CSV/TXT files in the server's working directory.

### Serial format

Each reading is a 6-line block terminated by `---`. The server's parser and
the dashboard match on these exact prefixes, so keep them in sync with the
sketch:

```
Acceleration X: <x>, Y: <y>, Z: <z>     (m/s^2)
Rotation X: <x>, Y: <y>, Z: <z>         (rad/s)
Rotation X: <x>, Y: <y>, Z: <z>         (deg/s)
Estimated Roll: <roll> °
Estimated Pitch: <pitch> °
Temperature: <t>                        (deg C)
---
```

Commands sent back to the board (newline-terminated): `imu:on` and `imu:off`
pause/resume streaming.

## Hardware

- An Arduino-compatible board with USB serial (the sketch stores calibration
  with the classic `EEPROM.put/get` API, as on AVR boards; see Troubleshooting
  for ESP32 notes).
- An MPU6050 breakout (e.g. GY-521), connected over I2C:

| MPU6050 pin | Connects to |
|-------------|------------|
| VCC | 3.3 V (or 5 V if your breakout has an onboard regulator, as GY-521 does) |
| GND | GND |
| SDA | Board I2C SDA (Uno/Nano: A4, Mega: 20, Leonardo: 2) |
| SCL | Board I2C SCL (Uno/Nano: A5, Mega: 21, Leonardo: 3) |

**Wiring picture**

![MPU6050 to Arduino and host PC](docs/wiring.png)

**Schematic**

![MPU6050 to Arduino and host PC, schematic](docs/schematic.svg)

On first boot (or after clearing EEPROM) the sketch calibrates itself for
about two seconds — keep the sensor flat and still, Z-axis up, until
"Calibration complete!" appears. Offsets are stored in EEPROM and reused on
later boots.

### Parts

<table>
  <tr>
    <td align="center" valign="top" width="50%"><img src="docs/components/gy521.jpg" width="250" alt="GY-521 board with the MPU6050"><br><b>GY-521 (MPU6050)</b><br>Motion sensor</td>
    <td align="center" valign="top" width="50%"><img src="docs/components/arduino_uno.jpg" width="250" alt="Arduino Uno R3"><br><b>Arduino Uno</b><br>Reads the sensor and sends serial data to the PC</td>
  </tr>
</table>

The photos show the type of part, not this exact build. Credits: [docs/CREDITS.md](docs/CREDITS.md).

### Arduino libraries

Install via the Arduino IDE Library Manager:

- **Adafruit MPU6050** (pulls in **Adafruit Unified Sensor** and Adafruit BusIO)
- `Wire` and `EEPROM` are bundled with the core.

Open the `MPU-Viewer/` sketch folder in the Arduino IDE, flash
`MPU-Viewer.ino`, then check the Serial Monitor at **115200 baud** — you
should see the blocks shown above.

## Running with Docker (recommended)

The whole server is containerized — flash the sketch, plug the board in, then:

```bash
cd "IMU HTTP Server"
docker compose up -d --build
```

Open **http://127.0.0.1:5000/**. Reports are written to `./reports/` on the
host (mounted volume). Configuration via environment variables (put them in a
`.env` file next to `docker-compose.yml` or export them before `up`):

| Variable | Default | Meaning |
|----------|---------|---------|
| `IMU_SERIAL_PORT` | `/dev/ttyACM0` | serial device passed through to the container |
| `IMU_BAUD_RATE` | `115200` | must match the sketch |
| `HTTP_PORT` | `5000` | host port the dashboard is published on |

Or with plain `docker run`:

```bash
docker build -t imu-http-server .
docker run -d --name imu-server --restart unless-stopped \
  --device /dev/ttyACM0 -p 5000:5000 -v "$PWD/reports:/reports" imu-http-server
```

Notes:

- The container runs as a non-root user in the `dialout` group (GID 20). If
  your serial device is group-owned by a different GID
  (`stat -c '%g' /dev/ttyACM0`), uncomment `group_add` in
  `docker-compose.yml` and put that GID there.
- The device must be plugged in when the container starts; to try the
  dashboard without hardware, comment out the `devices:` block (the server
  starts fine and shows serial errors in the stream).
- The image serves via gunicorn (single worker + threads — one background
  thread holds the serial port exclusively and keeps readings in memory) and
  has a built-in `HEALTHCHECK` on `/health`.

## Running without Docker

### Python setup

```bash
cd "IMU HTTP Server"
python3 -m venv venv
source venv/bin/activate        # Windows: venv\Scripts\activate
pip install -r requirements.txt
```

### Running

```bash
python3 Sensor_imu_server.py                          # defaults: /dev/ttyACM0 @ 115200, http://127.0.0.1:5000
python3 Sensor_imu_server.py -p /dev/ttyUSB0          # different serial port
python3 Sensor_imu_server.py --host 0.0.0.0           # expose the dashboard on your LAN
python3 Sensor_imu_server.py --help                   # all options
```

Defaults can also be set through environment variables: `IMU_SERIAL_PORT`,
`IMU_BAUD_RATE`, `IMU_HTTP_HOST`, `IMU_HTTP_PORT`, `IMU_REPORTS_DIR`.

Open **http://127.0.0.1:5000/** — a background thread opens the serial port at
startup and fans readings out to every connected dashboard. The page loads
three.js and fonts from CDNs, so the browser needs internet access.

## API endpoints

| Method | Route | Body | Description |
|--------|-------|------|-------------|
| GET | `/` | – | Dashboard page (also lists serial ports currently present) |
| GET | `/health` | – | Liveness probe (JSON `{"status":"ok"}`, used by the Docker healthcheck) |
| GET | `/stream` | – | Server-Sent Events stream of raw serial lines (up to 4 concurrent clients) |
| POST | `/send_command` | JSON `{"command": "imu:on"}` | Writes the command + `\n` to the board (max 64 chars) |
| POST | `/save_report` | form `format=json\|csv\|txt` | Saves accumulated readings to a report file |

## Report generation

Use the Save buttons on the dashboard, or call `/save_report` directly:

```bash
curl -X POST -d format=csv http://127.0.0.1:5000/save_report
```

Files are written to `IMU_REPORTS_DIR` (`--reports-dir`; default: the
directory the server was started from, or `./reports/` under Docker), named
`<port>_<baud>_<timestamp>.<ext>` (e.g. `ttyACM0_115200_20260719_101500.csv`).
`ReportGenerator.py` can also be run standalone (`python3 ReportGenerator.py`)
to see example output; JSON reports embed metadata (host, user, time) inside
the JSON document, TXT reports carry it as a header.

## Photos

Wiring pictures, schematics and part photos are in `docs/`. Photos of the real build go in `docs/photos/`.

<!-- Drop photos of your build into docs/photos/ and uncomment:
![Assembled build](docs/photos/build.jpg)
-->

## Troubleshooting

- **`Permission denied: '/dev/ttyACM0'`** — add yourself to the serial group
  and re-login: `sudo usermod -a -G dialout $USER` (some distros use `uucp`).
- **Wrong or missing port** — the dashboard's "Available Ports" list shows
  what the server can see; pass the right one with `-p`. USB-serial adapters
  usually appear as `/dev/ttyUSB0`, native-USB boards as `/dev/ttyACM0`,
  Windows as `COM3` etc.
- **Garbage characters / "Invalid data block"** — baud mismatch. The sketch
  uses 115200; keep `-b`/`IMU_BAUD_RATE` identical.
- **Port busy** — the background reader holds the port exclusively; close
  other serial monitors (Arduino IDE) before starting the server. Multiple
  dashboards can view the stream, but only up to `MAX_STREAM_CLIENTS` (4) at
  once — further tabs get HTTP 503 rather than hanging the worker thread pool.
- **Board restarts when the dashboard connects** — normal: most Arduinos
  auto-reset when the serial port is opened. The first block arrives after
  the sketch finishes setup (longer on first boot while it calibrates).
- **ESP32** — the ESP32 `EEPROM` emulation additionally needs
  `EEPROM.begin(size)` in `setup()` and `EEPROM.commit()` after writes;
  adapt `loadCalibration()`/`saveCalibration()` accordingly.
- **Stale link status** — shown when no serial line has arrived for 5 s;
  happens while the sketch calibrates (~2 s + sampling) or after `imu:off`.

---

Built by **Kassam Dakhlalah** - Robotics & AI Developer, Dubai UAE. 
Portfolio: **[kassam-dakhlalah.com](https://kassam-dakhlalah.com)** | [CV](https://kassam-dakhlalah.com/assets/Kassam-Dakhlalah-CV.pdf)
