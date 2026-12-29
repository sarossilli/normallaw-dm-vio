# Depth from one camera on the RK3588's NPU, next to DM-VIO. live/run.sh runs it.
#
# Its own image, apart from DM-VIO's: the YOLO26 model is AGPL-3.0, and nothing
# in DM-VIO may depend on it.
#
#   docker build -t normallaw-depth depth                  # for the Pi
#   docker build -t normallaw-depth-cpu --target cpu depth # to test on a PC

FROM python:3.12-slim-bookworm AS convert
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libglib2.0-0 libgomp1 \
    && rm -rf /var/lib/apt/lists/*
# The versions Ultralytics gives for rknn-toolkit2 2.3.2, which must be the same
# version as librknnrt below.
RUN pip install --no-cache-dir \
      ultralytics==8.4.265 torch==2.4.0 torchvision==0.19.0 rknn-toolkit2==2.3.2 \
      onnx==1.18.0 onnxslim==0.1.101 "numpy>=1.24,<2.2" "protobuf<7" "setuptools<82"
ADD --checksum=sha256:befed1b8561d8b2eaa66274b070cdfc9c44853bda6d6d62a04759f9383af74e9 \
    https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n-depth.pt /model/
COPY convert.py /
RUN python /convert.py /model/yolo26n-depth.pt 640 384 /model

FROM python:3.12-slim-bookworm AS base
RUN pip install --no-cache-dir "numpy>=1.24,<2.2" opencv-python-headless==4.11.0.86
COPY depth.py obstacles.py test_obstacles.py test_depth.py NOTICE.md /opt/depth/
ENTRYPOINT ["python3", "/opt/depth/depth.py"]

FROM base AS cpu
RUN pip install --no-cache-dir onnxruntime==1.26.0
COPY --from=convert /model/*.onnx /opt/depth/
CMD ["--model", "/opt/depth/yolo26n-640x384.onnx"]

FROM base AS npu
RUN pip install --no-cache-dir rknn-toolkit-lite2==2.3.2
ADD --checksum=sha256:d31fc19c85b85f6091b2bd0f6af9d962d5264a4e410bfb536402ec92bac738e8 --chmod=755 \
    https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v2.3.2/rknpu2/runtime/Linux/librknn_api/aarch64/librknnrt.so /usr/lib/
COPY --from=convert /model/*.rknn /opt/depth/
# Fails the build, not the flight, if a library is missing.
RUN python3 -c "import ctypes, rknnlite.api; ctypes.CDLL('/usr/lib/librknnrt.so')"
