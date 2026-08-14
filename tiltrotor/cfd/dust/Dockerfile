# DUST (PoliMi mid-fidelity VPM aerodynamics) build image — see docs/RESEARCH_DUST.md
# Path: unsupported-on-Windows -> documented Ubuntu 22.04 build inside Docker (GO decision).
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    gcc g++ gfortran cmake make git ca-certificates \
    liblapack-dev libopenblas-dev libcgns-dev libhdf5-dev \
    && rm -rf /var/lib/apt/lists/*
RUN git clone --depth 1 --branch 0.8.2-b https://public.gitlab.polimi.it/DAER/dust.git /opt/dust
WORKDIR /opt/dust/build
# CGNS include/lib paths for the Ubuntu packages (DUST CMake uses manual cache vars)
RUN cmake .. -DCMAKE_BUILD_TYPE=Release -DWITH_PRECICE=NO \
      -DCGNS_INC=/usr/include -DCGNS_LIB=/usr/lib/x86_64-linux-gnu/libcgns.so \
    && make -j4 && make install || (echo "BUILD FAILED — see log" && exit 1)
WORKDIR /work
CMD ["/bin/bash"]
