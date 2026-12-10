# underwaterSLAM_2D_lowCost (Hansen & Birk, ICRA 2024) -- ROS 2 Humble, CPU only.
#
# Build:
#   docker build --progress=plain -t osrr/constructor-robotics__underwaterslam_2d_lowcost:demo .
#
# Headless demo (default command): plays the bundled ValentinBunkerKellerNew rosbag (first
# DEMO_DURATION s, default 600) into ekfNode (DVL+IMU EKF) and rosSlamTest (FS2D sonar-scan
# registration + GTSAM pose graph), records the SLAM path, loop closures and the occupancy map,
# writes /out/{map.png,trajectory.png,slam_path.csv,ekf_path.csv,summary.json} and ends with
# "[demo] RESULT: PASS|FAIL".
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=44 \
#       -v $PWD/out:/out --name osrr_uwslam osrr/constructor-robotics__underwaterslam_2d_lowcost:demo
#   # whole 53-min bag:  -e DEMO_DURATION=0      faster playback: -e DEMO_RATE=2
#
# Upstream interactive workflow (needs X11): ros2 launch low_cost_underwater_slam exampleSlamRun.py
# then ros2 bag play /data/ValentinBunkerKellerNew

FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget unzip pkg-config \
        libboost-all-dev libtbb-dev libeigen3-dev libfftw3-dev libcgal-dev \
        libpng-dev libjpeg-dev \
        python3-numpy python3-matplotlib \
        ros-humble-rosbag2-storage-default-plugins ros-humble-ros2bag ros-humble-rosbag2-transport \
        ros-humble-tf2-geometry-msgs ros-humble-eigen3-cmake-module \
        ros-humble-visualization-msgs ros-humble-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

ARG JOBS=3

# GTSAM 4.2a7 with system Eigen (as in the upstream README)
RUN git clone https://github.com/borglab/gtsam.git /opt/src/gtsam && cd /opt/src/gtsam \
    && git checkout 4.2a7 \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGTSAM_USE_SYSTEM_EIGEN=ON \
         -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF \
         -DGTSAM_BUILD_PYTHON=OFF -DGTSAM_WITH_TBB=OFF -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
    && cmake --build build -j${JOBS} && cmake --install build && rm -rf /opt/src/gtsam

# OpenCV 4.7.0 (CMakeLists.txt requires >= 4.7.0; Jammy ships 4.5.4). Only the used modules.
RUN git clone --depth 1 -b 4.7.0 https://github.com/opencv/opencv.git /opt/src/opencv \
    && cmake -S /opt/src/opencv -B /opt/src/opencv/build -DCMAKE_BUILD_TYPE=Release \
         -DBUILD_LIST=core,imgproc,imgcodecs,highgui -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_OPENCL=OFF \
         -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_IPP=OFF -DWITH_ADE=OFF -DWITH_PROTOBUF=OFF \
         -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
         -DBUILD_opencv_python3=OFF -DBUILD_JAVA=OFF \
    && cmake --build /opt/src/opencv/build -j${JOBS} && cmake --install /opt/src/opencv/build \
    && rm -rf /opt/src/opencv && ldconfig

# Message definitions used by the bag (ping360_sonar_msgs, waterlinked_a50, px4_msgs, ...)
RUN mkdir -p /ws/src && git clone https://github.com/constructor-robotics/datasetMessageDefinitions.git /ws/src/datasetMessageDefinitions \
    && cd /ws/src/datasetMessageDefinitions && git checkout 62d8a5d

COPY . /ws/src/low_cost_underwater_slam

RUN source /opt/ros/humble/setup.bash && cd /ws \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 1 \
         --event-handlers console_direct+ \
    && rm -rf /ws/build /ws/log

# Bundled example bag
RUN mkdir -p /data && unzip -q /ws/src/low_cost_underwater_slam/data/ValentinBunkerKellerNew.zip -d /data

ENV DEMO_DURATION=600 DEMO_RATE=1.0 RCUTILS_LOGGING_USE_STDOUT=1 \
    FASTRTPS_DEFAULT_PROFILES_FILE=/ws/src/low_cost_underwater_slam/docker/fastdds.xml
WORKDIR /ws
ENTRYPOINT ["/ws/src/low_cost_underwater_slam/docker/entrypoint.sh"]
CMD ["/ws/src/low_cost_underwater_slam/docker/run_demo.sh"]
