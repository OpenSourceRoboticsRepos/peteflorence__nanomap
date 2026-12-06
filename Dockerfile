# NanoMap (ICRA 2018) - replication image (ROS-free build of the core library + benchmark harness)
#
# Build:  docker build --progress=plain -t osrr/peteflorence__nanomap:demo .
# Run:    docker run --rm --name osrr_nanomap osrr/peteflorence__nanomap:demo
#         (runs docker/run_demo.sh: upstream gtest suite from nanomap_ros, then the
#          synthetic fly-through benchmark NanoMap vs single-frame k-d tree vs OctoMap+EDT;
#          prints "[demo] RESULT: PASS|FAIL")
# Custom: docker run --rm osrr/peteflorence__nanomap:demo /opt/nanomap/build/nanomap_bench <binning> <frames> <history> <octo_res> <seed>
#
# The repo only contains the library sources; it lacks nanoflann_two.hpp, which is taken
# from the sibling repo peteflorence/nanomap_ros (pinned commit), together with its gtest file.
# pcl_conversions (ROS) is replaced by a stub header that includes only pcl/point_cloud.h.
FROM ubuntu:20.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake curl ca-certificates libeigen3-dev libpcl-dev \
      liboctomap-dev libdynamicedt3d-dev libgtest-dev \
    && rm -rf /var/lib/apt/lists/*

ARG NANOMAP_ROS_COMMIT=650e80b02f29c229d4f3b0a8514fab5cf9233b47
RUN mkdir -p /opt/nanomap/third_party && cd /opt/nanomap/third_party && \
    curl -fsSL -o nanoflann_two.hpp https://raw.githubusercontent.com/peteflorence/nanomap_ros/${NANOMAP_ROS_COMMIT}/src/nanoflann_two.hpp && \
    curl -fsSL -o test_nanomap.cpp https://raw.githubusercontent.com/peteflorence/nanomap_ros/${NANOMAP_ROS_COMMIT}/test/test_nanomap.cpp

COPY . /opt/nanomap/src
# The nanomap_ros test calls SetSensorRange(), which this (older) repo snapshot does not have
# (its sensor horizon is hard-coded to 10 m in fov_evaluator.cc): drop that call in the copy.
RUN sed '/SetSensorRange/d' /opt/nanomap/third_party/test_nanomap.cpp > /opt/nanomap/src/docker/bench/test_nanomap.cpp && \
    cmake -S /opt/nanomap/src/docker -B /opt/nanomap/build -DCMAKE_BUILD_TYPE=Release \
      -DNANOMAP_SRC_DIR=/opt/nanomap/src -DNANOFLANN_DIR=/opt/nanomap/third_party && \
    cmake --build /opt/nanomap/build -j3

WORKDIR /opt/nanomap
CMD ["bash", "/opt/nanomap/src/docker/run_demo.sh"]
