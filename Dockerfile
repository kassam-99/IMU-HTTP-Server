FROM python:3.12-slim

# Non-root user; joins dialout (GID 20 on Debian/Ubuntu) so serial devices
# mapped in with --device are accessible. If your host device uses another
# group, add it at run time (see docker-compose.yml group_add).
RUN addgroup --system app && adduser --system --ingroup app app \
    && adduser app dialout

WORKDIR /app

COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

COPY Sensor_imu_server.py ReportGenerator.py ./
COPY templates/ templates/

# In a container the server must bind 0.0.0.0 to be reachable from the host.
ENV IMU_SERIAL_PORT=/dev/ttyACM0 \
    IMU_BAUD_RATE=115200 \
    IMU_HTTP_HOST=0.0.0.0 \
    IMU_HTTP_PORT=5000 \
    IMU_REPORTS_DIR=/reports

RUN mkdir -p /reports && chown app:app /reports
VOLUME /reports

USER app
EXPOSE 5000

HEALTHCHECK --interval=30s --timeout=5s --start-period=10s \
    CMD python -c 'import os, urllib.request; urllib.request.urlopen("http://127.0.0.1:%s/health" % os.environ.get("IMU_HTTP_PORT", "5000"))' || exit 1

# Single worker: the app keeps state in memory and one background thread holds
# the serial port exclusively. Threads serve the SSE stream (capped via
# MAX_STREAM_CLIENTS) plus the other routes, leaving capacity for /health.
# --timeout 0 because /stream is a legitimately never-ending request.
CMD ["sh", "-c", "exec gunicorn --workers 1 --threads 8 --timeout 0 --bind ${IMU_HTTP_HOST}:${IMU_HTTP_PORT} Sensor_imu_server:app"]
