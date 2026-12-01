FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN sed -i "s|http://archive.ubuntu.com/ubuntu|http://fi.archive.ubuntu.com/ubuntu|g; s|http://security.ubuntu.com/ubuntu|http://fi.archive.ubuntu.com/ubuntu|g" /etc/apt/sources.list
RUN apt-get -o Acquire::http::Timeout=15 -o Acquire::https::Timeout=15 -o APT::Update::Error-Mode=any update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-humble-rmw-cyclonedds-cpp ros-humble-navigation2 ros-humble-nav2-bringup \
    ros-humble-slam-toolbox ros-humble-tf2-ros ros-humble-cv-bridge \
    python3-opencv python3-scipy python3-numpy python3-yaml && \
    python3 -c 'import cv2; assert hasattr(cv2,"aruco")' && rm -rf /var/lib/apt/lists/*
ENV PYTHONUNBUFFERED=1 HOME=/tmp OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
RUN groupadd --gid 10001 participant && useradd --uid 10001 --gid 10001 --no-create-home --home-dir /tmp --shell /bin/bash participant
COPY entrypoint.sh /entrypoint.sh
RUN chmod 755 /entrypoint.sh
COPY app/ /opt/go1/app/
COPY config/ /opt/go1/config/
RUN chmod -R a+rX /opt/go1
USER participant:participant
WORKDIR /opt/go1
ENTRYPOINT ["/entrypoint.sh"]
CMD ["T5"]
