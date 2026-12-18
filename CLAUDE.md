# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Fatrop (IROS 2023, "FATROP: A Fast Constrained Optimal Control Problem Solver for Robot
Trajectory Optimization and Control", Vanroye et al.) is a C++17 interior-point solver for
nonlinear optimal control problems (OCPs). It exploits the stage-wise OCP structure with a
generalized Riccati recursion that also handles stage-wise equality constraints, uses BLASFEO
for small dense linear algebra, and borrows the globalization (filter line search,
restoration phase) from Ipopt. Recent versions (1.x, this checkout) also expose a dense NLP
interface and a block-sparse "graph" NLP interface (SLAM / bundle adjustment), plus Lie-group
(manifold) variables.

## Build

Requires BLASFEO (installed, found with `find_package(blasfeo)`, or `-DWITH_BUILD_BLASFEO=ON`
to fetch it) and CMake >= 3.14.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON -DBUILD_EXAMPLES=ON
cmake --build build -j3
cd build && ctest          # GoogleTest unit tests (143 tests)
```

Options: `BUILD_TESTS`, `BUILD_EXAMPLES`, `BUILD_WITH_C_INTERFACE`, `BUILD_SHARED_LIBS`,
`FATROP_ENABLE_ASAN`, `WITH_BUILD_GTEST`. With CMake < 3.24 install a system GoogleTest
(`libgtest-dev`), because the fetch fallback uses `DOWNLOAD_EXTRACT_TIMESTAMP`.
The `examples/casadi` target runs `generate_casadi.py` at configure time (needs CasADi Python)
and is skipped otherwise.

## Run

- C++ examples land in `build/examples/{ocp,dense,graph,casadi}/`, e.g.
  `build/examples/ocp/quadrotor_lie_example` (exit code 0 on convergence).
- CasADi interface: `opti.solver('fatrop', {'structure_detection': 'manual', 'nx':..., 'nu':...,
  'ng':..., 'N':...})`; see `examples/casadi/quadrotor_example.py` (solves a quadrotor
  point-to-point OCP with Ipopt and with Fatrop).

## Architecture

- `include/fatrop/` headers, `src/` implementation:
  - `ip_algorithm/` interior-point algorithm (filter, line search, restoration, mu update)
  - `ocp/` OCP problem type: `OcpAbstract` user interface (`ocp_abstract.hpp`),
    Riccati-based augmented-system solver, problem info / Jacobian / Hessian containers
  - `dense/`, `graph/` alternative NLP problem types reusing the same IP algorithm
  - `linear_algebra/` BLASFEO wrappers (matrix, vector, LU)
  - `common/` options registry, timing statistics, printing
- `c_interface/` C API; `fatropgen/` Python package for CasADi-based code generation;
  `unittest/` GoogleTest suites; `docs/` Sphinx sources.

## Docker

- `Dockerfile` (upstream): Ubuntu 22.04, BLASFEO and Fatrop cloned from GitHub, CasADi 3.7.2
  built from source with Ipopt+MUMPS and the Fatrop plugin. Works unchanged.
- `docker/Dockerfile.demo` (replication): layered on the upstream image, rebuilds Fatrop from
  the local checkout with tests/examples, adds `libgtest-dev`, runs as non-root user `fatrop`.
- `docker/demo/run_demo.sh`: ctest, 13 C++ examples, and `docker/demo/bench_quadrotor.py`
  (Ipopt-MUMPS vs Fatrop timing on the CasADi quadrotor example); prints
  `[demo] RESULT: PASS|FAIL`.

```
DOCKER_BUILDKIT=0 docker build --cpuset-cpus 0-2 -t fatrop:upstream .
docker build -f docker/Dockerfile.demo --build-arg BASE_IMAGE=fatrop:upstream -t fatrop:demo .
docker run --rm fatrop:demo
```
