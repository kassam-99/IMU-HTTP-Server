"""Flask server that streams live MPU6050 IMU data from a serial port.

Data flow:
    MPU-Viewer.ino (MPU6050 over I2C)
        --USB serial--> get_serial_data()  (line reader + block parser)
        --Server-Sent Events (/stream)--> templates/Sensor_imu_server.html
    Accumulated readings can be exported with /save_report (Report_Generator),
    and simple text commands ("imu:on" / "imu:off") can be sent back to the
    board with /send_command.

Configuration: the environment variables below provide defaults; command-line
flags override them (run with --help).
"""

import argparse
import os
import threading
import time

import serial
import serial.tools.list_ports
from flask import Flask, render_template, Response, request, jsonify

# Import your Report Generator class
from ReportGenerator import Report_Generator

app = Flask(__name__)

# ------------------------------ Configuration ------------------------------
SERIAL_PORT = os.environ.get('IMU_SERIAL_PORT', '/dev/ttyACM0')
BAUD_RATE = int(os.environ.get('IMU_BAUD_RATE', '115200'))
HTTP_HOST = os.environ.get('IMU_HTTP_HOST', '127.0.0.1')
HTTP_PORT = int(os.environ.get('IMU_HTTP_PORT', '5000'))
REPORTS_DIR = os.environ.get('IMU_REPORTS_DIR', '.')
MAX_RECORDS = 10000       # cap on accumulated readings (bounds memory use)
MAX_BUFFER_LINES = 100    # cap on unparsed line buffer (wrong-baud noise, etc.)
MAX_COMMAND_LEN = 64      # longest command /send_command will forward
# ----------------------------------------------------------------------------

data_all = []                   # Accumulated parsed readings
data_lock = threading.Lock()    # Guards data_all
serial_lock = threading.Lock()  # Guards active_ser
active_ser = None               # Serial handle owned by the active /stream reader

def parse_sensor_data(lines):
    """
    Parse sensor data from a list of lines in the format:
    Acceleration X: ..., Y: ..., Z: ...
    Rotation X: ..., Y: ..., Z: ... (rad/s)
    Rotation X: ..., Y: ..., Z: ... (°/s)
    Estimated Roll: ... °
    Estimated Pitch: ... °
    Temperature: ...

    Returns a list of dicts with structured data.
    """
    parsed_data = []
    i = 0
    while i + 5 < len(lines):
        try:
            acc_line = lines[i]
            rot_line1 = lines[i + 1]
            rot_line2 = lines[i + 2]
            roll_line = lines[i + 3]
            pitch_line = lines[i + 4]
            temp_line = lines[i + 5]

            # Validate line prefixes to ensure correct data block
            if not (acc_line.startswith("Acceleration X:") and
                    rot_line1.startswith("Rotation X:") and
                    rot_line2.startswith("Rotation X:") and
                    roll_line.startswith("Estimated Roll:") and
                    pitch_line.startswith("Estimated Pitch:") and
                    temp_line.startswith("Temperature:")):
                i += 1
                continue

            # Acceleration
            acc_parts = acc_line.split(',')
            acc_x = float(acc_parts[0].split(':')[1].strip())
            acc_y = float(acc_parts[1].split(':')[1].strip())
            acc_z = float(acc_parts[2].split(':')[1].strip())

            # Rotation (rad/s)
            rot_parts1 = rot_line1.split(',')
            rot1_x = float(rot_parts1[0].split(':')[1].strip())
            rot1_y = float(rot_parts1[1].split(':')[1].strip())
            rot1_z = float(rot_parts1[2].split(':')[1].strip())

            # Rotation (°/s)
            rot_parts2 = rot_line2.split(',')
            rot2_x = float(rot_parts2[0].split(':')[1].strip())
            rot2_y = float(rot_parts2[1].split(':')[1].strip())
            rot2_z = float(rot_parts2[2].split(':')[1].strip())

            # Roll and Pitch
            roll = float(roll_line.split(':')[1].strip().replace("°", ""))
            pitch = float(pitch_line.split(':')[1].strip().replace("°", ""))

            # Temperature
            temp = float(temp_line.split(':')[1].strip())

            reading = {
                "Acceleration": {"X": acc_x, "Y": acc_y, "Z": acc_z},
                "Rotation (rad/s)": {"X": rot1_x, "Y": rot1_y, "Z": rot1_z},
                "Rotation (Deg/s)": {"X": rot2_x, "Y": rot2_y, "Z": rot2_z},
                "Roll": roll,
                "Pitch": pitch,
                "Temperature": temp,
                "Timestamp": time.strftime("%Y-%m-%d %H:%M:%S")
            }

            parsed_data.append(reading)
            i += 6  # Move to next set
        except Exception as e:
            print(f"Parsing error at line {i}: {e}")
            i += 1  # Skip malformed data
    return parsed_data

def get_serial_data():
    """
    Yield raw serial lines forever, reconnecting automatically on serial
    errors. Complete reading blocks (terminated by "---") are parsed and
    appended to data_all. The port is opened exclusively and is closed when
    the streaming client disconnects or the server shuts down.
    """
    global data_all, active_ser
    ser = None
    buffer_lines = []

    try:
        while True:
            try:
                if ser is None or not ser.is_open:
                    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1, exclusive=True)
                    with serial_lock:
                        active_ser = ser
                    print(f"Connected to {SERIAL_PORT} at {BAUD_RATE} baud")
                    time.sleep(2)  # Allow time for connection to stabilize
                    ser.reset_input_buffer()

                if ser.in_waiting > 0:
                    line = ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        buffer_lines.append(line)

                        if line == "---":  # End of block
                            parsed = parse_sensor_data(buffer_lines)
                            if parsed:
                                with data_lock:
                                    data_all.extend(parsed)
                                    del data_all[:-MAX_RECORDS]  # keep newest MAX_RECORDS
                            buffer_lines = []  # Reset buffer after processing
                        elif len(buffer_lines) > MAX_BUFFER_LINES:
                            buffer_lines = buffer_lines[-10:]  # Drop stale unparsable lines

                        yield line + '\n'

                time.sleep(0.05)  # Small delay to prevent CPU overuse

            except serial.SerialException as e:
                yield f"Error: Serial port issue - {e}\n"
                with serial_lock:
                    if active_ser is ser:
                        active_ser = None
                if ser and ser.is_open:
                    ser.close()
                ser = None
                time.sleep(2)  # Wait before attempting to reconnect

            except Exception as e:
                yield f"Error: Unexpected issue - {e}\n"
                time.sleep(2)
    finally:
        # Runs on client disconnect (GeneratorExit) and on server shutdown,
        # so the serial port is always released.
        with serial_lock:
            if active_ser is ser:
                active_ser = None
        if ser is not None and ser.is_open:
            ser.close()
            print(f"Closed {SERIAL_PORT}")

@app.route('/')
def index():
    """Render the dashboard along with the serial ports currently present."""
    ports = serial.tools.list_ports.comports()
    port_list = [f"{port.device}: {port.description}" for port in ports]
    return render_template('Sensor_imu_server.html', ports=port_list)  # Updated to match the HTML filename

@app.route('/stream')
def stream():
    """Server-Sent Events endpoint that relays raw serial lines to the browser."""
    def generate():
        for line in get_serial_data():
            yield f"data: {line}\n\n"
    return Response(generate(), mimetype='text/event-stream')

@app.route('/send_command', methods=['POST'])
def send_command():
    """Forward a short text command (JSON body: {"command": "..."}) to the board."""
    data = request.get_json(silent=True)
    cmd = data.get('command') if isinstance(data, dict) else None
    if not isinstance(cmd, str) or not cmd.strip() or len(cmd) > MAX_COMMAND_LEN:
        return jsonify({"status": "error", "message": "Invalid or missing 'command'."}), 400
    cmd = cmd.strip()

    try:
        with serial_lock:
            if active_ser is not None and active_ser.is_open:
                # Reuse the connection held by the /stream reader.
                active_ser.write((cmd + '\n').encode('utf-8'))
            else:
                with serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1) as ser:
                    ser.write((cmd + '\n').encode('utf-8'))
        return jsonify({"status": "success", "message": f"Command {cmd} sent."})
    except serial.SerialException as e:
        return jsonify({"status": "error", "message": f"Failed to send command: {e}"}), 500

@app.route('/save_report', methods=['POST'])
def save_report():
    """Save all accumulated readings as a JSON, CSV, or TXT report."""
    fmt = (request.form.get('format') or '').lower()  # 'json', 'csv', 'txt'
    if fmt not in ('json', 'csv', 'txt'):
        return jsonify({"status": "error", "message": "Invalid format."}), 400

    with data_lock:
        records = list(data_all)
    if not records:
        return jsonify({"status": "error", "message": "No data available to save."})

    # Build a filesystem-safe filename ("/dev/ttyACM0" would otherwise be
    # treated as an absolute path into /dev).
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    port_tag = os.path.basename(SERIAL_PORT) or "serial"
    os.makedirs(REPORTS_DIR, exist_ok=True)
    filename = os.path.join(REPORTS_DIR, f"{port_tag}_{BAUD_RATE}_{timestamp}")
    generator = Report_Generator()

    try:
        if fmt == 'json':
            generator.JSON_GenerateReport(records, filename + ".json")
        elif fmt == 'csv':
            generator.CSV_GenerateReport(records, filename + ".csv")
        else:
            generator.TXT_GenerateReport(records, filename + ".txt")

        return jsonify({"status": "success", "message": f"{fmt.upper()} report saved as {filename}.{fmt}"})
    except Exception as e:
        return jsonify({"status": "error", "message": f"Failed to save report: {e}"}), 500

def parse_args():
    """Parse command-line options; they override the environment defaults."""
    parser = argparse.ArgumentParser(description="IMU HTTP dashboard server")
    parser.add_argument('-p', '--serial-port', default=SERIAL_PORT,
                        help=f"serial device of the IMU board (default: {SERIAL_PORT})")
    parser.add_argument('-b', '--baud', type=int, default=BAUD_RATE,
                        help=f"serial baud rate (default: {BAUD_RATE})")
    parser.add_argument('--host', default=HTTP_HOST,
                        help=f"HTTP bind address, use 0.0.0.0 for LAN access (default: {HTTP_HOST})")
    parser.add_argument('--http-port', type=int, default=HTTP_PORT,
                        help=f"HTTP port (default: {HTTP_PORT})")
    parser.add_argument('--reports-dir', default=REPORTS_DIR,
                        help=f"directory reports are written to (default: {REPORTS_DIR})")
    parser.add_argument('--debug', action='store_true',
                        help="enable Flask debug mode (development only)")
    return parser.parse_args()

if __name__ == '__main__':
    args = parse_args()
    SERIAL_PORT = args.serial_port
    BAUD_RATE = args.baud
    REPORTS_DIR = args.reports_dir
    print(f"Serial: {SERIAL_PORT} @ {BAUD_RATE} baud | Dashboard: http://{args.host}:{args.http_port}/")
    try:
        app.run(debug=args.debug, host=args.host, port=args.http_port, threaded=True)
    except KeyboardInterrupt:
        print("\nShutting down.")
