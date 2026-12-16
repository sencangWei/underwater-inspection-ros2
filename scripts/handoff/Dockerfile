FROM ros:humble-ros-base-jammy@sha256:a18afd4a42ad603579d03b9012385dfeaf2e848423f0a6c41699766e7849c86c
RUN apt-get -o Acquire::Retries=3 update && \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    libgl1-mesa-dri libglx-mesa0 libgl1 libegl1 libopengl0 mesa-utils \
    libsdl2-2.0-0 libfreetype6 libgoogle-glog0v5 libgflags2.2 libcholmod3 libspqr2 \
    libmetis5 libtbb2 libatlas3-base libtinyxml2-9 unzip zstd \
    python3-opencv python3-scipy python3-yaml python3-transforms3d python3-pil \
    python3-matplotlib python3-pytest python3-psutil python3-networkx \
    ros-humble-cv-bridge ros-humble-image-transport ros-humble-rosbag2 \
    ros-humble-rmw-fastrtps-cpp ros-humble-tf2-ros ros-humble-tf-transformations && \
    rm -rf /var/lib/apt/lists/*
ENV PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp
WORKDIR /home/awei/underwater-inspection-ros2
