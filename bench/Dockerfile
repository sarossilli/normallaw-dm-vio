# DM-VIO, built two ways from one compile:
#   bench  runs recorded flights and measures how fast this computer is
#   live   runs on a USB camera and shows the result in a browser
#
# bench/run.sh and live/run.sh build these, through bench/build.sh.
#
# Ubuntu 22.04, not 24.04: GTSAM 4.2a6 is the version DM-VIO asks for, and it
# predates the compiler and Boost in 24.04.

FROM ubuntu:22.04 AS build
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake git pkg-config \
      libboost-all-dev libeigen3-dev libopencv-dev libsuitesparse-dev \
      libtbb-dev libyaml-cpp-dev \
      libegl1-mesa-dev libgl1-mesa-dev libglew-dev \
    && rm -rf /var/lib/apt/lists/*

ARG GTSAM_REF=fb3f42f7f67cfc7420b1f89bc361037fd7f57bd6
ARG PANGOLIN_REF=dd801d244db3a8e27b7fe8020cd751404aa818fd
# Each compiler job here wants up to 2 GB.
ARG JOBS=4

RUN set -e; \
    fetch() { git init -q "$2"; git -C "$2" fetch -q --depth 1 "$1" "$3"; git -C "$2" checkout -q FETCH_HEAD; }; \
    fetch https://github.com/borglab/gtsam /src/gtsam "$GTSAM_REF"; \
    fetch https://github.com/stevenlovegrove/Pangolin /src/pangolin "$PANGOLIN_REF"

RUN cmake -S /src/gtsam -B /build/gtsam -DCMAKE_BUILD_TYPE=Release \
      -DGTSAM_POSE3_EXPMAP=ON -DGTSAM_ROT3_EXPMAP=ON \
      -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
      -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
      -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_BUILD_TIMING_ALWAYS=OFF \
    && cmake --build /build/gtsam -j "$JOBS" --target install \
    && rm -rf /build/gtsam

# Only because dmvio_dataset does not build without it. Nothing opens a window.
RUN cmake -S /src/pangolin -B /build/pangolin -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
    && cmake --build /build/pangolin -j "$JOBS" --target install \
    && rm -rf /build/pangolin

# Remembers what it compiled, so a change to DM-VIO compiles only the files it
# touches. The memory is a cache mount: it stays on the computer that builds,
# and Dockerfile.ccache carries it from run to run on GitHub.
RUN apt-get update && apt-get install -y --no-install-recommends ccache \
    && rm -rf /var/lib/apt/lists/*

COPY CMakeLists.txt /src/dmvio/
COPY cmake /src/dmvio/cmake
COPY src /src/dmvio/src
COPY test /src/dmvio/test
COPY thirdparty /src/dmvio/thirdparty
RUN --mount=type=cache,id=dmvio-ccache,target=/root/.cache/ccache \
    export CCACHE_MAXSIZE=500M \
    && cmake -S /src/dmvio -B /build/dmvio -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
    && cmake --build /build/dmvio -j "$JOBS" --target dmvio_dataset dmvio_live \
    && strip -o /dmvio_dataset /build/dmvio/bin/dmvio_dataset \
    && strip -o /dmvio_live /build/dmvio/bin/dmvio_live \
    && rm -rf /build/dmvio && ccache --show-stats

# EuRoC timestamps and ground truth, from the DM-VIO authors' tools (BSD-3).
ARG TOOLS_REF=4d26603a6d0ad21ab98c7ddf19b349dc5d9364f5
RUN set -e; git init -q /src/tools; cd /src/tools; \
    git fetch -q --depth 1 https://github.com/lukasvst/dm-vio-python-tools "$TOOLS_REF"; \
    git checkout -q FETCH_HEAD; mkdir /ref; \
    cp -r groundtruth_files/euroc/gtFiles /ref/gt; \
    cp -r groundtruth_files/euroc/timesFiles /ref/times; \
    cp LICENSE /ref/LICENSE.tools; \
    mkdir /out; cp -a /usr/local/lib/*.so* /out/

FROM ubuntu:22.04 AS bench
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      libboost-chrono1.74.0 libboost-filesystem1.74.0 \
      libboost-serialization1.74.0 libboost-thread1.74.0 libboost-timer1.74.0 \
      libdc1394-25 libegl1 libgl1 libglew2.2 libopengl0 \
      libopencv-highgui4.5d libopencv-imgcodecs4.5d \
      libtbb12 libyaml-cpp0.7 \
      ca-certificates python3-numpy \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /out /usr/local/lib
COPY --from=build /dmvio_dataset /usr/local/bin/
COPY --from=build /ref /opt/dmvio
COPY LICENSE configs/euroc.yaml bench/bench.py bench/fetch.py /opt/dmvio/
# Fails the build, not the flight, if a library is missing.
RUN ldconfig && ! ldd /usr/local/bin/dmvio_dataset | grep "not found"
WORKDIR /data
ENTRYPOINT ["python3"]

FROM bench AS live
RUN apt-get update && apt-get install -y --no-install-recommends python3-opencv \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /dmvio_live /usr/local/bin/
COPY live/server.py live/calibrate.py live/calibrate_imu.py live/imu.py live/index.html /opt/dmvio/live/
RUN ! ldd /usr/local/bin/dmvio_live | grep "not found"
ENTRYPOINT ["python3", "/opt/dmvio/live/server.py"]
