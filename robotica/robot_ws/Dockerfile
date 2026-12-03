FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive

# Instala KDL (C++ e Python), ferramentas URDF/Xacro e bibliotecas para análise
RUN apt-get update && apt-get install -y \
    ros-jazzy-orocos-kdl-vendor \
    ros-jazzy-kdl-parser \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-xacro \
    python3-pykdl \
    python3-scipy \
    python3-matplotlib \
    python3-colcon-common-extensions \
    python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# Carrega o ambiente do ROS 2 e do workspace automaticamente no terminal
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
    && echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> /root/.bashrc

# Ativa cores no terminal e nos logs do ROS 2
ENV TERM=xterm-256color
ENV RCUTILS_COLORIZED_OUTPUT=1
RUN echo "export PS1='\[\033[01;32m\]\u@\h\[\033[00m\]:\[\033[01;34m\]\w\[\033[00m\]\$ '" >> /root/.bashrc \
    && echo "alias ls='ls --color=auto'" >> /root/.bashrc \
    && echo "alias grep='grep --color=auto'" >> /root/.bashrc
WORKDIR /ros2_ws