FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG BUILD_TYPE=RelWithDebInfo
ARG WITH_CUDA=OFF

ENV DEBIAN_FRONTEND=${DEBIAN_FRONTEND}
ENV BUILD_TYPE=${BUILD_TYPE}
ENV WITH_CUDA=${WITH_CUDA}
ENV PATH="/workspace/build/bin:${PATH}"

RUN apt-get update \
    && apt-get install --no-install-recommends --yes \
       build-essential \
       ca-certificates \
       cmake \
       freeglut3-dev \
       git \
       libboost-filesystem-dev \
       libboost-system-dev \
       libeigen3-dev \
       libgl1-mesa-dev \
       libglu1-mesa-dev \
       libglew-dev \
       libpng-dev \
       libx11-dev \
       libxrandr-dev \
       libxi-dev \
       libxxf86vm-dev \
       ninja-build \
       pkg-config \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY . /workspace

# A plain clone may contain an empty submodule directory. The public Pangolin
# history contains the pinned legacy revision used by this project.
RUN if [ ! -f /workspace/External/Pangolin/CMakeLists.txt ]; then \
      rm -rf /workspace/External/Pangolin; \
      git clone --depth 1 --branch v0.5 https://github.com/stevenlovegrove/Pangolin.git /workspace/External/Pangolin; \
    fi

RUN cmake \
      -S /workspace \
      -B /workspace/build \
      -G Ninja \
      -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
      -DMT_OBJSLAM_BUILD_GUI=ON \
      -DMT_OBJSLAM_BUILD_CLI=ON \
      -DMT_OBJSLAM_FETCH_PANGOLIN=OFF \
      -DWITH_CUDA="${WITH_CUDA}" \
      -DWITH_FFMPEG=OFF \
      -DWITH_OPENMP=ON \
      -DWITH_PNG=ON \
    && cmake --build /workspace/build --parallel

COPY docker/entrypoint.sh /usr/local/bin/mt-objslam-entrypoint
RUN chmod +x /usr/local/bin/mt-objslam-entrypoint

ENTRYPOINT ["/usr/local/bin/mt-objslam-entrypoint"]
CMD ["TrackerMapper_CLI"]
