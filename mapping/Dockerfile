# ═══════════════════════════════════════════════════════════════════════════════
#  drone-map:dgx: the drone's flight logs into a map, on the DGX Spark (GB10, arm64, CUDA 13).
#
#    ./build.sh            builds it (20-40 min, once)
#    ./map.sh FLIGHT.zip   runs it
#
#  Built FROM the UGV's image (~/UGV, docker/Dockerfile.dgx), which already has what is hardest to get on this
#  machine: NVIDIA's PyTorch for Blackwell on arm64 with CUDA 13, SAM 3 / 3.1 (facebookresearch/sam3, pinned), and
#  the fix for the GB10's wrong bf16 patch-embedding convolution (ugv_semantics/sam3_segmenter.py, mounted at run
#  time from ~/UGV). Building FROM it shares those 13 GB of layers instead of downloading them again.
#
#  Added here:
#    COLMAP 4.2.1 from source, with CUDA for sm_121: SIFT features and matching on the GPU, and since 4.0 GLOMAP's
#      global mapper as `colmap global_mapper`. Ubuntu 24.04's apt COLMAP is 3.9 without CUDA, there is no apt
#      GLOMAP, and pycolmap has no arm64 wheels.
#    gsplat 1.5.3 (Gaussian splatting), compiled ahead of time for sm_121, so no 2-minute JIT build on each run.
#    PyAV: the drone's H.265 frame by frame (the base's ffmpeg has no H.264/H.265 decoder).
#
#  The pipeline's own code (dronemap/) is NOT copied in: map.sh mounts the repository, so a change to it needs no
#  rebuild.
# ═══════════════════════════════════════════════════════════════════════════════
ARG BASE_IMAGE=ugv:dgx
FROM ${BASE_IMAGE}

ARG COLMAP_REF=4.2.1
ARG CUDA_ARCH=121
ARG GSPLAT_REF=v1.5.3
ARG JOBS=16

USER root
ENV DEBIAN_FRONTEND=noninteractive

# COLMAP's dependencies from its install page (colmap.github.io/install.html), minus the GUI (Qt) and with OpenBLAS
# instead of Intel MKL, which has no arm64 build. The opencv4 folder: Ubuntu's OpenImageIO CMake config names it
# whether or not OpenCV's headers are installed (the same workaround as COLMAP's install page).
RUN apt-get update && apt-get install -y --no-install-recommends \
        git ninja-build build-essential \
        libboost-program-options-dev libboost-graph-dev libboost-system-dev \
        libeigen3-dev libopenimageio-dev openimageio-tools libmetis-dev \
        libgoogle-glog-dev libgtest-dev libgmock-dev libsqlite3-dev libglew-dev \
        libcgal-dev libceres-dev libsuitesparse-dev libcurl4-openssl-dev libssl-dev \
        libopenblas-openmp-dev \
    && rm -rf /var/lib/apt/lists/* \
    && mkdir -p /usr/include/opencv4

# COLMAP: CUDA for the GB10 (sm_121; the build machine needs no GPU), no GUI or OpenGL (nothing here has a display).
# Boost >= 1.84, PoseLib and faiss are fetched by COLMAP's own CMake. ONNX off: it is only for COLMAP's learned
# features (ALIKED, LightGlue), which this pipeline does not use, and the arm64 ONNX Runtime 1.30 archive COLMAP
# fetches is broken (its CMake config names lib64/libonnxruntime.so.1.30.0, the archive has lib/).
RUN git clone --depth 1 --branch ${COLMAP_REF} https://github.com/colmap/colmap.git /tmp/colmap \
    && cmake -S /tmp/colmap -B /tmp/colmap/build -GNinja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCUDA_ENABLED=ON -DCMAKE_CUDA_ARCHITECTURES=${CUDA_ARCH} \
        -DGUI_ENABLED=OFF -DOPENGL_ENABLED=OFF -DTESTS_ENABLED=OFF -DONNX_ENABLED=OFF \
        -DBLA_VENDOR=OpenBLAS \
    && cmake --build /tmp/colmap/build --parallel ${JOBS} \
    && cmake --install /tmp/colmap/build \
    && rm -rf /tmp/colmap \
    && colmap help | head -n 3 \
    && colmap help | grep -q global_mapper

# gsplat, compiled now for sm_121 (TORCH_CUDA_ARCH_LIST). Its setup.py compiles the CUDA code as C++17, and the base's
# torch 2.15 headers need C++20 (std::bit_width, std::strong_ordering): "namespace std has no member bit_width".
# --no-deps and --no-build-isolation: the base pins NVIDIA's own torch in /etc/pip/constraint.txt, and anything that
# lets pip resolve torch from PyPI swaps in a generic wheel without Blackwell kernels. numpy stays below 2 for ROS
# (see the UGV's install_semantics.sh). tifffile writes the maps as GeoTIFFs.
RUN printf 'numpy<2\n' > /tmp/numpy-pin.txt \
    && git clone --depth 1 --branch ${GSPLAT_REF} --recursive --shallow-submodules \
        https://github.com/nerfstudio-project/gsplat.git /tmp/gsplat \
    && sed -i 's/"-std=c++17"/"-std=c++20"/' /tmp/gsplat/setup.py \
    && grep -q '"-std=c++20"' /tmp/gsplat/setup.py \
    && cd /tmp/gsplat \
    && TORCH_CUDA_ARCH_LIST="12.1" MAX_JOBS=${JOBS} python3 -m pip install --no-cache-dir --no-deps --no-build-isolation . \
    && cd / && rm -rf /tmp/gsplat \
    && python3 -m pip install --no-cache-dir -c /tmp/numpy-pin.txt jaxtyping rich "av>=14" tifffile \
    && python3 -c "import gsplat, av, tifffile; from gsplat.cuda._backend import _C; assert _C is not None; print('gsplat', gsplat.__version__, 'av', av.__version__)"

# Every command starts through bash: NGC's shell startup (/etc/shinit_v2 via BASH_ENV) checks whether CUDA's
# forward-compatibility driver (13.5, newer than the GB10's 580 driver) works here and puts it on the library path.
# Without it, a program started directly (python3) gets the host's older driver, and COLMAP's PatchMatch stereo
# fails with "the provided PTX was compiled with an unsupported toolchain".
ENTRYPOINT ["/bin/bash", "-c", "exec \"$@\"", "bash"]
# The host's user (uid 1000 = the base's `ugv`), so the maps written into mounted folders are the pilot's files.
USER ugv
WORKDIR /workspace
CMD ["bash"]
