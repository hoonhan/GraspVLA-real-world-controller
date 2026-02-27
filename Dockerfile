 FROM osrf/ros:noetic-desktop-full

##################
# libfranka build
##################

# Download and build the required franka libraries
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    libpoco-dev \
    libeigen3-dev \
    libfmt-dev

RUN apt-get install -y lsb-release curl
RUN mkdir -p /etc/apt/keyrings
RUN curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc | tee /etc/apt/keyrings/robotpkg.asc

RUN echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.asc] http://robotpkg.openrobots.org/packages/debian/pub $(lsb_release -cs) robotpkg" | tee /etc/apt/sources.list.d/robotpkg.list

RUN apt-get update
RUN apt-get install -y robotpkg-casadi=3.6.7 robotpkg-pinocchio

RUN git clone --recursive https://github.com/frankaemika/libfranka -b 0.19.0 # only for FR3
WORKDIR /libfranka
RUN mkdir build
WORKDIR /libfranka/build
RUN cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/opt/openrobots/lib/cmake -DBUILD_TESTS=OFF ..
RUN cmake --build . -j8

# Make a Debian package and install it
RUN cpack -G DEB
RUN dpkg -i libfranka*.deb

##################
# franka_ros build
##################

# Setup ROS catkin workspace
WORKDIR /catkin_ws
RUN mkdir src
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/noetic/setup.sh && catkin_init_workspace src

# Add lines to the bashrc file that source ROS
RUN echo "source /ros_entrypoint.sh" >> /root/.bashrc
RUN echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc

RUN git clone --recursive https://github.com/frankarobotics/franka_ros -b noetic-devel src/franka_ros

# Patch franka_ros CMakeLists to use C++17 (required for libfranka 0.19.0)
RUN find /catkin_ws/src/franka_ros -name "CMakeLists.txt" -exec sed -i 's/CMAKE_CXX_STANDARD 14/CMAKE_CXX_STANDARD 17/g' {} \;

RUN rosdep install --from-paths src --ignore-src --rosdistro noetic -y --skip-keys libfranka 
ENV CMAKE_PREFIX_PATH="/opt/openrobots/lib/cmake:${CMAKE_PREFIX_PATH}"
RUN source /opt/ros/noetic/setup.sh && cd /catkin_ws && \
    catkin_make -DCMAKE_BUILD_TYPE=Release \
            -DFranka_DIR=/libfranka/build \
            2>&1 | tee /tmp/catkin_build.log

RUN source /catkin_ws/devel/setup.sh

RUN git clone https://github.com/JS00000/serl_franka_controllers.git src/serl_franka_controllers \
    && git -C src/serl_franka_controllers checkout 7cb70a1af8ffd4acdffaa106ccf04fef8cf30959
RUN source /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release \
            -DFranka_DIR=/libfranka/build

RUN sed -i 's/realtime_config: enforce/realtime_config: ignore/g' /catkin_ws/src/franka_ros/franka_control/config/franka_control_node.yaml
RUN sed -i 's/publish_rate: 30  # \[Hz\]/publish_rate: 100  # \[Hz\]/g' /catkin_ws/src/franka_ros/franka_control/config/default_controllers.yaml

RUN apt install -y python3-pip
COPY requirements.txt .
RUN python3 -m pip install -r requirements.txt