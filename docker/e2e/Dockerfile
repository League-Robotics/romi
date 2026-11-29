# Test client image of the end-to-end level (tests/e2e): the ROS 2 Kilted image
# plus what the tests need and the robot does not (matplotlib for the square
# tour chart, headless). NOT used by the robot-side containers.
#
# Build: docker build -t romi-e2e docker/e2e   (scripts/sim-up.sh and
# scripts/tests.d/70-e2e.sh build it when missing)
ARG BASE=romi-ros-kilted
FROM ${BASE}
RUN apt-get update && apt-get install -y --no-install-recommends python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*
ENV MPLBACKEND=Agg
