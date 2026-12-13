# TOP-UAV (IROS 2023): time-optimal point-mass trajectory planner, Python version.
#
# CPU only, headless. Python 3.9 with the exact versions pinned in requirements.txt
# (numpy 1.24.2, scipy 1.10.0, cvxpy 1.3.0, matplotlib 3.6.3, pytest 5.3.5;
# requirements.txt is UTF-16 encoded, pip decodes it from the BOM).
#
# Build (from the repository root):
#   docker build -t osrr/fzi-forschungszentrum-informatik__top_uav_py:demo .
#
# Run the demo (pytest tests.py + docker/run_demo.py: main.py example with the
# sota/basic/improved planners, trajectory limit/boundary checks, 200 random
# problems basic vs improved; prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_top_uav_py osrr/fzi-forschungszentrum-informatik__top_uav_py:demo
# Keep the 3-D plot of the example on the host:
#   mkdir -p out && docker run --rm --name osrr_top_uav_py -v "$PWD/out:/out" \
#     -e DEMO_OUTPUT_DIR=/out --user "$(id -u):$(id -g)" \
#     osrr/fzi-forschungszentrum-informatik__top_uav_py:demo
# Options: -e DEMO_N_RANDOM=200 -e DEMO_SEED=0 -e DEMO_V_MAX=4 -e DEMO_A_MAX=1
# Interactive shell:
#   docker run --rm -it --name osrr_top_uav_py osrr/fzi-forschungszentrum-informatik__top_uav_py:demo bash
FROM python:3.9-slim-bookworm

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    MPLBACKEND=Agg \
    PYTHONPATH=/opt/top_uav_py

WORKDIR /opt/top_uav_py
COPY requirements.txt .
RUN pip install -r requirements.txt

COPY . .
RUN chmod 755 docker/run_demo.sh \
    && useradd --create-home --uid 1000 demo

USER demo
CMD ["docker/run_demo.sh"]
