# Host big-endian PPC64 verification image for shar-ps3 & libps2cell.
# Adds powerpc64-linux-gnu GCC/G++ and qemu-ppc64 on top of the PS3 toolchain image.
# Build docker/ps3 first, then:
#   docker build -t shar-host:1 docker/host
ARG BASE_IMAGE=shar-ps3dev:1
FROM ${BASE_IMAGE}

RUN apt-get update && apt-get install -y --no-install-recommends \
    gcc-powerpc64-linux-gnu g++-powerpc64-linux-gnu \
    libc6-dev-ppc64-cross binutils-powerpc64-linux-gnu \
    qemu-user make \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
