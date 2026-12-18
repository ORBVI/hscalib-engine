ARG BASE_IMAGE=ubuntu:20.04
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive \
    MPLBACKEND=Agg \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        ninja-build \
        pkg-config \
        python3-dev \
        python3-matplotlib \
        python3-numpy \
        python3-opencv \
        python3-scipy \
        python3-yaml \
        libblas-dev \
        libboost-all-dev \
        libeigen3-dev \
        liblapack-dev \
        libopencv-dev \
        libsuitesparse-dev \
        libtbb-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /source
