# One image, two flavours: --build-arg ROS_DISTRO=humble (Ubuntu 22.04) or jazzy (Ubuntu 24.04).
# Both run Gazebo Harmonic: Humble gets it from the OSRF repo (ros-humble-ros-gzharmonic),
# Jazzy's default ros-gz already pairs with Harmonic.
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base
ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends curl lsb-release gnupg python3-numpy python3-pil \
 && if [ "$ROS_DISTRO" = "humble" ]; then \
      curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
      && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list \
      && apt-get update && apt-get install -y --no-install-recommends gz-harmonic ros-humble-ros-gzharmonic; \
    else \
      apt-get install -y --no-install-recommends ros-jazzy-ros-gz; \
    fi \
 && apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-rosbridge-server python3-pip \
 && PIP_BREAK_SYSTEM_PACKAGES=1 pip3 install --no-cache-dir "pyarrow>=14" \
 && rm -rf /var/lib/apt/lists/*
COPY app /app
RUN chmod +x /app/entrypoint.sh
ENV DATA=/data
EXPOSE 8000 9090
CMD ["/app/entrypoint.sh"]
