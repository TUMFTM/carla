# Declare the argument for the image tag
ARG IMAGE_TAG=latest
ARG GIT_BRANCH
ARG GIT_CLONE_USER
ARG GIT_CLONE_TOKEN
ARG PACKAGE_SUFFIX=tum_0_9_15

# Use the argument in the FROM instruction
FROM carla-prerequisites:${IMAGE_TAG}

ARG GIT_BRANCH
ARG GIT_CLONE_USER
ARG GIT_CLONE_TOKEN
ARG PACKAGE_SUFFIX

USER carla
WORKDIR /home/carla

RUN cd /home/carla && \
    if [ -z "${GIT_BRANCH+x}" ]; then \
      git clone --depth 1 "https://github.com/TUMFTM/carla.git"; \
    else \
      git clone --depth 1 --branch "${GIT_BRANCH}" "https://github.com/TUMFTM/carla.git"; \
    fi

WORKDIR /home/carla/carla
RUN ./Update.sh
# RUN make CarlaUE4Editor
RUN make PythonAPI > pythonapi.out
#RUN make build.utils
RUN make package ARGS="--archive-sufix=${PACKAGE_SUFFIX}" > package.out
  # rm -r /home/carla/carla/Dist
WORKDIR /home/carla/carla
