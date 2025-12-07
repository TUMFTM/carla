
# run the docker container as:
#
# sudo -E docker run --rm --gpus all -it --net=host carla:latest /bin/bash

FROM nvidia/vulkan:1.1.121-cuda-10.1--ubuntu18.04
#FROM nvidia/vulkan:1.3-470 #ubuntu20.04

#RUN apt-key adv --fetch-keys "https://developer.download.nvidia.com/compute/cuda/repos/ubuntu1804/x86_64/3bf863cc.pub"
RUN apt-key adv --fetch-keys "https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/3bf863cc.pub"

RUN packages='build-essential libsdl2-2.0 xserver-xorg libvulkan1 libomp5 python3 python3-pip python3-numpy python3-dev libpng-dev libtiff5-dev \
    libjpeg-dev \
    tzdata \
    sed \
    curl \
    unzip \
    autoconf \
    libtool \
    rsync \
    libxml2-dev \
    git \
    aria2 \
    x11-xserver-utils \
    libxrandr2'&& \
    apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y $packages --no-install-recommends &&\
    pip3 install -Iv setuptools==47.3.1 && \
    pip3 install distro

#RUN pip3 install pygame==2.5.1


RUN useradd -m carla

COPY --chown=carla:carla . /home/carla

USER carla
WORKDIR /home/carla
RUN rm -rf *.Dockerfile *.py
RUN echo $(lsb_release -a) && tar -xf *.tar.gz
RUN rm *.tar.gz

#RUN find . -name "*.whl" -exec pip3 install {} \;
#RUN cd /home/carla/PythonAPI/carla/dist/ && pip3 install *.whl
#RUN pip3 install *.whl

# you can also run CARLA in offscreen mode with -RenderOffScreen
# CMD /bin/bash CarlaUE4.sh -RenderOffScreen
CMD /bin/bash CarlaUE4.sh
