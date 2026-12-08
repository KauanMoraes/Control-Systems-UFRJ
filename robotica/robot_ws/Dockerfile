FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive

# Instala KDL (C++ e Python), ferramentas URDF/Xacro e bibliotecas para análise
RUN apt-get update && apt-get install -y \
    ros-jazzy-orocos-kdl-vendor \
    liburdfdom-dev \
    ros-jazzy-urdf \
    ros-jazzy-kdl-parser \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-xacro ros-jazzy-rclpy \
    liburdfdom-tools \
    python3-pykdl \
    python3-pip python3-dev build-essential ros-jazzy-urdfdom-py \
    python3-scipy python3-opencv \
    python3-matplotlib python3-numpy \
    python3-colcon-common-extensions \
    python3-rosdep \
    sudo git openssh-client \
    nano vim tmux \
    bash-completion \
    && rm -rf /var/lib/apt/lists/* 
    # && python3 -m pip install --no-cache-dir --break-system-packages "numpy<2" roboticstoolbox-python

# 1. Instala o gerador de stubs e cria os arquivos .pyi do PyKDL em uma pasta global
RUN python3 -m pip install --no-cache-dir --break-system-packages pybind11-stubgen \
    && pybind11-stubgen PyKDL -o /usr/local/share/typings

# 2. Configura o VS Code para instalar Python/Pylance e reconhecer o PyKDL automaticamente
LABEL devcontainer.metadata='[{ \
  "customizations": { \
    "vscode": { \
      "extensions": [ \
        "ms-python.python", \
        "ms-python.vscode-pylance" \
      ], \
      "settings": { \
        "python.languageServer": "Pylance", \
        "python.defaultInterpreterPath": "/usr/bin/python3", \
        "python.analysis.stubPath": "/usr/local/share/typings", \
        "python.analysis.extraPaths": [ \
          "/opt/ros/jazzy/lib/python3.12/site-packages", \
          "/usr/lib/python3/dist-packages" \
        ] \
      } \
    } \
  } \
}]'

# ---------- Configuração do Usuário (espelha UID/GID do host) ----------
ARG USERNAME=kauan_moraes
ARG UID=1000
ARG GID=1000

RUN set -eux; \
    if getent passwd $UID > /dev/null; then \
        EXISTING_USER=$(getent passwd $UID | cut -d: -f1); \
        echo "UID já existe: $EXISTING_USER → renomeando para $USERNAME"; \
        usermod -l $USERNAME $EXISTING_USER; \
        usermod -d /home/$USERNAME -m $USERNAME; \
        groupmod -n $USERNAME $EXISTING_USER || true; \
    else \
        echo "Criando novo usuário $USERNAME"; \
        groupadd -g $GID $USERNAME || true; \
        useradd -m -u $UID -g $GID -s /bin/bash $USERNAME; \
    fi; \
    echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers

# ---------- Preparar known_hosts global (evita pedido de confirmação) ----------
RUN mkdir -p -m 0755 /etc/ssh && \
    ssh-keyscan gitlab.com >> /etc/ssh/ssh_known_hosts

# ---------- Configuração SSH para usar as chaves do host ----------
ENV GIT_SSH_COMMAND="ssh"

# ---------- Diretório do Workspace do Usuário ----------
ARG WORKSPACE=robot_ws

RUN mkdir -p /home/$USERNAME/$WORKSPACE/src && \
    chown -R $USERNAME:$USERNAME /home/$USERNAME/$WORKSPACE

# ---------- ROS 2 e Cores no Terminal ----------
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc && \
    echo "if [ -f /home/$USERNAME/$WORKSPACE/install/setup.bash ]; then source /home/$USERNAME/$WORKSPACE/install/setup.bash; fi" >> /etc/bash.bashrc && \
    sed -i 's/#force_color_prompt=yes/force_color_prompt=yes/' /home/$USERNAME/.bashrc

USER $USERNAME
WORKDIR /home/$USERNAME/$WORKSPACE

CMD ["/bin/bash"]

# docker build \
#   --build-arg USERNAME=$USER \
#   --build-arg UID=$(id -u) \
#   --build-arg GID=$(id -g) \
#   --build-arg WORKSPACE=robot_ws \
#   -t ros2_jazzy_kdl .

# docker run -it -d \
#   --name ros2_robot_sim \
#   --net=host \
#   --env="DISPLAY=$DISPLAY" \
#   --env="QT_X11_NO_MITSHM=1" \
#   --env="TERM=xterm-256color" \
#   --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
#   --volume="$HOME/.ssh:/home/$USER/.ssh:ro" \
#   --device=/dev/dri:/dev/dri \
#   --volume="$(pwd)/src:/home/$USER/robot_ws/src" \
#   ros2_jazzy_kdl tail -f /dev/null