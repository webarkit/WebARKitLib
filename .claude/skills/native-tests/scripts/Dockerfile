# Image for /native-tests: the system .github/workflows/test.yml runs on (ubuntu-24.04),
# with the packages it installs. build-essential and cmake come preinstalled on the CI
# runner; ca-certificates lets CMake download GoogleTest and OpenCV over HTTPS.
FROM ubuntu:24.04
RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential cmake ca-certificates libjpeg-dev zlib1g-dev \
 && rm -rf /var/lib/apt/lists/*
