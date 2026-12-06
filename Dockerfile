# Blox-Net (ICRA 2025) -- offline physics part: PyBullet stability check and
# Monte-Carlo perturbation redesign, CPU-only, headless (p.DIRECT + TinyRenderer).
#
# The VLM design generation (OpenAI GPT-4o / DALL-E via bloxnet/utils/gpt_client.py) is NOT
# exercised: no API key is used and nothing is sent to external services. Instead the demo
# evaluates hand-written designs in the exact JSON format the VLM is asked to output
# (docker/designs/*.json) built from the bundled blockset (blocksets/printed_blocks.json).
#
# Build:
#   docker build --progress=plain -t osrr/apgoldberg1__blox-net-coderelease:demo .
# Run demo (prints "[demo] RESULT: PASS|FAIL"; writes images/JSON to /out):
#   docker run --rm --name osrr_bloxnet -u $(id -u):$(id -g) -v $PWD/out:/out osrr/apgoldberg1__blox-net-coderelease:demo
# Options (env): MC_TRIALS (robustness trials per design, default 30), MC_SIGMA_MM (default 2.0),
#   DESIGNS (comma-separated names from docker/designs, default all)
FROM python:3.10-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 MPLBACKEND=Agg PYTHONUNBUFFERED=1 MPLCONFIGDIR=/tmp/mpl
RUN apt-get update && apt-get install -y --no-install-recommends build-essential \
    && rm -rf /var/lib/apt/lists/*

# Dependencies from pyproject.toml, minus pyvista (optional renderer) and with headless OpenCV.
RUN pip install numpy==1.26.4 scipy==1.13.1 matplotlib==3.9.2 pandas==2.2.3 tqdm==4.66.5 \
        pybullet==3.2.6 opencv-python-headless==4.10.0.84 pillow==10.4.0 \
        python-dotenv==1.0.1 openai==1.51.0 requests

WORKDIR /bloxnet
COPY . /bloxnet
RUN pip install --no-deps -e . && mkdir -p /out

CMD ["python", "docker/demo/run_demo.py", "--out", "/out"]
