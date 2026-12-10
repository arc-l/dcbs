# DCBS / SCBS (Guo & Yu, IROS 2023, "Efficient Heuristics for Multi-Robot Path Planning in
# Crowded Environments") -- C++ MAPF solvers with pybind11 bindings (Grids, MAPF).
#
# Build:  docker build --progress=plain -t osrr/arc-l__dcbs:demo .
# Demo (headless benchmark, ~5 min on 16 cores, prints "[demo] RESULT: PASS|FAIL"):
#         docker run --rm --name osrr_dcbs osrr/arc-l__dcbs:demo
# Options (env): DEMO_CASES=3 (instances per point), DEMO_TIMEOUT=20 (s per run),
#                DEMO_JOBS=8 (parallel runs), DEMO_SEED=0
#         docker run --rm --name osrr_dcbs -e DEMO_CASES=5 -e DEMO_TIMEOUT=60 osrr/arc-l__dcbs:demo
# Interactive:
#         docker run --rm -it --name osrr_dcbs osrr/arc-l__dcbs:demo bash
#         python3 -c "import Grids, MAPF; print(MAPF.DDECBS)"
#
# Notes: OR-tools v9.5 C++ binary release (the code uses the old StarGraph/MaxFlow API that later
# OR-tools removed). The DDM sub-problem databases (data/ddm-database/2x3-*.db and
# database/3x3-obs-*.db, loaded by relative path) are not in this repo; they are fetched from
# arc-l/ddm at a pinned commit. Solvers must run with /dcbs as the working directory.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake ca-certificates curl \
        python3 python3-dev python3-numpy python3-scipy pybind11-dev \
    && rm -rf /var/lib/apt/lists/*

# OR-tools 9.5 C++ (headers + libortools + bundled abseil/protobuf, with CMake config)
ARG ORTOOLS_URL=https://github.com/google/or-tools/releases/download/v9.5/or-tools_amd64_ubuntu-22.04_cpp_v9.5.2237.tar.gz
RUN mkdir -p /opt/ortools && curl -fsSL "$ORTOOLS_URL" | tar xz -C /opt/ortools --strip-components=1 \
    && rm -rf /opt/ortools/examples /opt/ortools/share/doc
ENV LD_LIBRARY_PATH=/opt/ortools/lib

# DDM databases (arc-l/ddm, commit e3acd44, 2021-03-19), ~42 MB
ARG DDM_RAW=https://raw.githubusercontent.com/arc-l/ddm/e3acd44b319c1573c6263e457a8fc0d3a785dace/DDM/DDM/database
RUN mkdir -p /dcbs/data/ddm-database /dcbs/database \
    && for i in 1 2 3 4 5 6; do curl -fsSL "$DDM_RAW/2x3-$i.db" -o /dcbs/data/ddm-database/2x3-$i.db; done \
    && for i in 1 2 3 4 5 6 7 8; do curl -fsSL "$DDM_RAW/3x3-obs-$i.db" -o /dcbs/database/3x3-obs-$i.db; done \
    && test "$(wc -l < /dcbs/data/ddm-database/2x3-1.db)" -ge 1

COPY . /dcbs
WORKDIR /dcbs
RUN cmake -S docker -B build -DCMAKE_PREFIX_PATH=/opt/ortools -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j"$(nproc)" \
    && cp build/*.so /dcbs/ \
    && python3 -c "import Grids, MAPF; print('import OK')"
ENV PYTHONPATH=/dcbs PYTHONUNBUFFERED=1

CMD ["python3", "/dcbs/docker/run_benchmark.py"]
