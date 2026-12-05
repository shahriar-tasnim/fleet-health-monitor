# Fleet Health Monitor test image: ROS 2 Jazzy (Ubuntu 24.04, Python 3.12) + MuJoCo + fleet_core
FROM ros:jazzy-ros-base

# Same layout as on your machine: a venv that can also see ROS's apt Python packages
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-venv python3-pip libgl1 \
 && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH=/opt/venv/bin:$PATH

WORKDIR /ws
# Copy requirements first so Docker caches this slow layer when only code changes
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

COPY fleet_core/ fleet_core/
RUN pip install --no-cache-dir -e "fleet_core[test]"

# Default command: run the test suite (with ROS sourced, like a real shell)
CMD ["bash", "-c", "source /opt/ros/jazzy/setup.bash && pytest fleet_core -q"]
