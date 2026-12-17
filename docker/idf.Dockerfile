# Firmware toolchain: ESP-IDF (pinned) + what the micro-ROS component needs
# to cross-build its static library, + host gcc/cmake for unit tests.
# The same image is used locally (scripts/build.ps1) and in CI.
FROM espressif/idf:v5.5.7

RUN apt-get update \
 && apt-get install -y --no-install-recommends rsync build-essential \
 && rm -rf /var/lib/apt/lists/*

# micro-ROS builds its libraries with colcon inside the IDF Python venv.
# (IDF venv pip called directly: export.sh needs bash and sets the env at runtime.)
RUN /opt/esp/python_env/idf5.5_py3.12_env/bin/pip install --no-cache-dir \
      catkin_pkg colcon-common-extensions lark empy==3.3.4

# Builds happen in a Docker volume mounted here (fast, unlike a Windows bind mount).
WORKDIR /work
