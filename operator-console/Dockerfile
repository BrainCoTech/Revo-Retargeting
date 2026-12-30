ARG BASE_IMAGE=ubuntu:22.04
FROM ${BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8
WORKDIR /opt/revo3
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl && \
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros.gpg && \
    echo '4a91c49af0d6f0016108b93698782b596c27ccd836937e18e0e36c3347dc602f  /usr/share/keyrings/ros.gpg' | sha256sum -c - && \
    echo 'deb [arch=amd64 signed-by=/usr/share/keyrings/ros.gpg] http://packages.ros.org/ros2/ubuntu jammy main' > /etc/apt/sources.list.d/ros2.list
ARG ROS_APT_MIRROR=http://packages.ros.org/ros2/ubuntu
COPY install-deps.sh ./
RUN echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros.gpg] $ROS_APT_MIRROR jammy main" > /etc/apt/sources.list.d/ros2.list && \
    bash install-deps.sh && rm -rf /var/lib/apt/lists/*
COPY requirements.txt ./
RUN python3 -m venv --system-site-packages venv && \
    venv/bin/pip install --no-cache-dir -r requirements.txt
COPY start.sh smoke.py ./
ENTRYPOINT ["bash", "/opt/revo3/start.sh"]
