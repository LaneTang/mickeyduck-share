FROM mickeyduck:jazzy
USER root
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rosbridge-server python3-opencv python3-websocket python3-smbus v4l-utils \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir --break-system-packages \
    'gpiod>=2.2.2,<3' adafruit-circuitpython-vl53l0x adafruit-extended-bus
ENV PYTHONPATH=/ws
