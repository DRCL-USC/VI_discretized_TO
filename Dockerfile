# VI_discretized_TO (ICRA 2025) -- headless GNU Octave replication
#
# The upstream code is MATLAB (Symbolic Math Toolbox + CasADi + Simulink).
# This image runs the trajectory-optimisation part with GNU Octave 7.3,
# octave-symbolic (SymPy) for the dynamics generation and the official
# CasADi 3.6.7 Octave build (IPOPT + MUMPS). Simulink validation cannot run.
#
# Build:
#   docker build -t osrr/drcl-usc__vi_discretized_to:demo .
# Run the default demo (single/double pendulum and cart-pendulum solved with
# Euler and VI + open-loop replay accuracy check, then the paper's 2D A1
# quadruped triple backflip with VI):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#       -v "$PWD/out:/out" -e VITO_OUT=/out osrr/drcl-usc__vi_discretized_to:demo
# Run a single example (folder name of the upstream example):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#       osrr/drcl-usc__vi_discretized_to:demo /opt/vito/docker/run_demo.sh 2_DoublePendulum
# VITO_DEMOS can list the examples run by default (space separated).

FROM debian:bookworm

ARG DEBIAN_FRONTEND=noninteractive
ARG CASADI_VERSION=3.6.7

RUN apt-get update && apt-get install -y --no-install-recommends \
        octave octave-symbolic python3-sympy python3-mpmath \
        ca-certificates curl unzip gnuplot-nox \
    && rm -rf /var/lib/apt/lists/*

# CasADi Octave bindings (the bundled MATLAB mex files do not load in Octave)
RUN curl -fsSL -o /tmp/casadi.zip \
        "https://github.com/casadi/casadi/releases/download/${CASADI_VERSION}/casadi-${CASADI_VERSION}-linux64-octave7.3.0.zip" \
    && mkdir -p /opt/casadi && unzip -q /tmp/casadi.zip -d /opt/casadi && rm /tmp/casadi.zip

# Only the MATLAB sources are needed (the bundled CasADi MATLAB builds are skipped)
COPY 1_SinglePendulum /opt/vito/1_SinglePendulum
COPY 2_DoublePendulum /opt/vito/2_DoublePendulum
COPY 3_CartPole /opt/vito/3_CartPole
COPY 3_5_CartPendulum /opt/vito/3_5_CartPendulum
COPY 4_SingleAcrobat /opt/vito/4_SingleAcrobat
COPY 5_DoubleAcrobat /opt/vito/5_DoubleAcrobat
COPY 6_Hector_2D /opt/vito/6_Hector_2D
COPY 7_Quadruped_2D /opt/vito/7_Quadruped_2D
COPY Utilities/Functions /opt/vito/Utilities/Functions
COPY docker /opt/vito/docker

ENV CASADI_DIR=/opt/casadi \
    VITO_ROOT=/opt/vito

# The symbolic dynamics of the 7-DOF quadruped take ~15 min with SymPy:
# generate them once here (without simplify(), mathematically identical);
# the small examples are generated at run time.
RUN chmod +x /opt/vito/docker/run_demo.sh \
    && VITO_SIMPLIFY=0 octave-cli --eval \
        "addpath('/opt/vito/docker/octave'); vito_gen('/opt/vito/7_Quadruped_2D', '/opt/vito/generated')" \
    && test -f /opt/vito/generated/7_Quadruped_2D_dynamics/generated.txt \
    && useradd -m -u 1000 vito

USER vito
WORKDIR /home/vito
CMD ["/opt/vito/docker/run_demo.sh"]
