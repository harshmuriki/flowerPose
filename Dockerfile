# FlowerPose (ICRA 2025, "Robotic 3D Flower Pose Estimation for Small-Scale Urban Farms")
# Pose-estimation stage on the bundled FarmBot strawberry scans, CPU only, headless.
#
# Build:   docker build -t osrr/harshmuriki__flowerpose:demo .
# Run:     docker run --rm osrr/harshmuriki__flowerpose:demo
#          -> fits superellipsoid / paraboloid / plane to every detected flower of
#             plants Data4..Data10 (paper plants 1..7), compares with Table I and prints
#             "[demo] RESULT: PASS|FAIL".
# Options: -e FLOWERPOSE_PLANTS="4 5"        run a subset of plants
#          -e FLOWERPOSE_OUT=/out -v $PWD/out:/out   keep results.csv and the full log
#
# The flower detections are the released outputs in "Final Results/Test3 Final"; the
# detection stage (deeplearning/) calls the hosted Roboflow API and is not run here.
# The upstream script is used through docker/pose_estimation_all.patch (portable paths,
# missing "import json", no interactive Open3D window).

FROM python:3.11-slim-bookworm

ENV PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONUNBUFFERED=1 \
    MPLBACKEND=Agg \
    FLOWERPOSE_ROOT=/flowerPose \
    FLOWERPOSE_SCRIPT=/opt/flowerpose/Pose_Estimation_All.py

RUN apt-get update && apt-get install -y --no-install-recommends \
        libgomp1 libgl1 libegl1 libx11-6 patch \
    && rm -rf /var/lib/apt/lists/*

# Versions from requirements.txt (subset used by the pose-estimation script)
RUN pip install \
        numpy==1.26.4 scipy==1.15.2 matplotlib==3.10.1 open3d==0.19.0 \
        pyransac3d==0.6.0 json5==0.10.0

COPY ["pose estimation/Pose_Estimation_All.py", "/opt/flowerpose/Pose_Estimation_All.py"]
COPY docker /flowerPose/docker
# (the target is named explicitly: GNU patch cannot parse the space in "pose estimation/")
RUN patch /opt/flowerpose/Pose_Estimation_All.py /flowerPose/docker/pose_estimation_all.patch

COPY ["Final Results/Test3 Final", "/flowerPose/Final Results/Test3 Final"]
COPY FinalDatasets /flowerPose/FinalDatasets

RUN useradd -m -u 1000 flower
USER flower
WORKDIR /home/flower
CMD ["python3", "/flowerPose/docker/run_demo.py"]
