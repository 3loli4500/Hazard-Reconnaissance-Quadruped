# HRQ in one image: ROS 2 Jazzy, Gazebo Harmonic, the robot's upstream code and the hrq_* packages
# (SYS-ENV-03). Build and start it with compose, from the workspace root:
#   docker compose -f docker/compose.yaml up --build
# docker/Dockerfile.dockerignore lists what is left out of the build.

# Only the package.xml files. The slow installation of the dependencies below is repeated when one
# of them changes, not with every code change.
FROM ros:jazzy AS manifests
COPY src /ws/src
RUN find /ws/src -type f ! -name package.xml -delete

FROM ros:jazzy
SHELL ["/bin/bash", "-c"]
WORKDIR /ws

RUN apt-get update \
  && apt-get install -y --no-install-recommends curl git python3-pip python3-vcstool \
  && rm -rf /var/lib/apt/lists/*

# The detector on the GPU: ONNX Runtime and cuDNN (the project's own script), and the parts of
# CUDA 12 they need. Without a GPU the detector runs on the CPU (SYS-ENV-05).
COPY src/hrq_perception/scripts/setup_gpu.sh /tmp/setup_gpu.sh
RUN /tmp/setup_gpu.sh \
  && rm -rf /root/hrq_data/onnxruntime-gpu/download \
  && pip install --no-cache-dir --no-deps --target /tmp/cuda \
    nvidia-cublas-cu12==12.6.4.1 nvidia-cuda-runtime-cu12==12.6.77 \
    nvidia-cufft-cu12==11.3.0.4 nvidia-curand-cu12==10.3.7.77 \
  && cp -P /tmp/cuda/nvidia/*/lib/*.so* /root/hrq_data/onnxruntime-gpu/lib/ \
  && rm -rf /tmp/cuda /tmp/setup_gpu.sh

# The robot's upstream code at the pinned version, and the dependencies of every package.
COPY hrq.repos .
RUN mkdir -p src/external && vcs import src/external < hrq.repos
COPY --from=manifests /ws/src src
RUN apt-get update && rosdep update \
  && rosdep install --from-paths src --ignore-src -r -y \
    --dependency-types build --dependency-types buildtool --dependency-types build_export \
    --dependency-types buildtool_export --dependency-types exec \
  && rm -rf /var/lib/apt/lists/*

COPY src src
# Without `git lfs pull` the meshes, textures and the detection model are only small text files.
RUN if grep -rlq "^version https://git-lfs" src/hrq_*/models; then \
    echo "Run 'git lfs pull' first: the large files are missing." >&2; exit 1; fi
RUN source /opt/ros/jazzy/setup.bash \
  && colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
  && rm -rf build log

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "hrq_bringup", "hrq.launch.py"]
