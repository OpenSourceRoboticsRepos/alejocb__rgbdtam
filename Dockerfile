# RGBDTAM (IROS 2017) -- RGB-D tracking and mapping on CPU, ROS Indigo / Ubuntu 14.04.
#
# Build:
#   docker build --progress=plain -t osrr/alejocb__rgbdtam:demo .
#
# Headless demo on TUM RGB-D fr3/long_office_household (the README's sequence, 1.48 GB tgz).
# The demo downloads/extracts it into /data if it is not there; mount a host dir to cache it:
#   docker run --rm --name osrr_rgbdtam -v /some/host/dir:/data osrr/alejocb__rgbdtam:demo
# The run feeds the image folder through rgbdtam (use_ros: 0 folder mode), under Xvfb for the
# PCL viewer, then computes the keyframe ATE against groundtruth.txt and prints
#   [demo] RESULT: PASS|FAIL
# Results (PLY reconstruction, trajectories) are copied to /data/results_rgbdtam/.
#
# Options (env): ROS_MASTER_PORT (default 11376), SEQ (TUM sequence name, fr3 intrinsics in data.yml),
#   MAX_FRAMES (truncate sequence), ATE_MAX (PASS threshold in m, default 0.10).
#
# Interactive with a real display (ROS-bag mode as in the README):
#   xhost +local:docker
#   docker run --rm -it --name osrr_rgbdtam -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       osrr/alejocb__rgbdtam:demo bash

FROM ros:indigo-perception

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# apt: ROS indigo comes from snapshots.ros.org (already configured in the base image)
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake wget ca-certificates curl \
        libsuitesparse-dev libblas-dev liblapack-dev libeigen3-dev libboost-all-dev \
        libflann-dev libvtk5-dev libqhull-dev \
        ros-indigo-pcl-ros ros-indigo-cv-bridge ros-indigo-image-transport ros-indigo-tf \
        ros-indigo-cmake-modules \
        xvfb libgl1-mesa-dri libgl1-mesa-glx mesa-utils python-numpy \
    && rm -rf /var/lib/apt/lists/*

# rgbdtam needs PCL >= 1.7.2 (PCLVisualizer::updateCoordinateSystemPose); trusty ships 1.7.1.
# Build only the PCL 1.7.2 modules rgbdtam uses, into /usr/local.
RUN mkdir -p /tmp/pcl && cd /tmp/pcl \
    && curl -sL https://github.com/PointCloudLibrary/pcl/archive/pcl-1.7.2.tar.gz | tar xz --strip-components=1 \
    && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DBUILD_apps=OFF -DBUILD_examples=OFF -DBUILD_tools=OFF -DBUILD_global_tests=OFF \
        -DBUILD_features=OFF -DBUILD_keypoints=OFF -DBUILD_registration=OFF -DBUILD_segmentation=OFF \
        -DBUILD_surface=OFF -DBUILD_recognition=OFF -DBUILD_people=OFF -DBUILD_outofcore=OFF \
        -DBUILD_tracking=OFF -DBUILD_stereo=OFF -DBUILD_ml=OFF \
        -DWITH_OPENNI=OFF -DWITH_OPENNI2=OFF -DWITH_PCAP=OFF -DWITH_LIBUSB=OFF -DWITH_QT=OFF \
        -DWITH_CUDA=OFF -DWITH_ENSENSO=OFF -DWITH_DAVIDSDK=OFF -DWITH_DSSDK=OFF -DWITH_RSSDK=OFF \
    && make -j12 && make install && ldconfig && rm -rf /tmp/pcl

# Workspace: catkin_ws/src/rgbdtam (the code writes results to the CWD-relative path src/rgbdtam/src/...)
WORKDIR /catkin_ws
COPY . /catkin_ws/src/rgbdtam

# ThirdParty (DBoW2, g2o, segment) as in build_thirdparty.sh + ORB vocabulary from ORB-SLAM2
RUN cd /catkin_ws/src/rgbdtam && sh build_thirdparty.sh \
    && curl -sL https://github.com/raulmur/ORB_SLAM2/raw/master/Vocabulary/ORBvoc.txt.tar.gz \
       | tar xz -C ThirdParty/DBoW2 \
    && ls -la ThirdParty/DBoW2/ORBvoc.txt ThirdParty/DBoW2/lib ThirdParty/g2o/lib

RUN source /opt/ros/indigo/setup.bash \
    && catkin_make -DPCL_DIR=/usr/local/share/pcl-1.7 -DCMAKE_BUILD_TYPE=Release -j8 \
    && ls -la devel/lib/rgbdtam/rgbdtam

RUN chmod +x /catkin_ws/src/rgbdtam/docker/*.sh /catkin_ws/src/rgbdtam/docker/*.py
CMD ["/catkin_ws/src/rgbdtam/docker/run_demo.sh"]
