# Kestrel toolchain image. It holds tools only: the repo is mounted at /work when it runs.
#
# Pinned: base image by digest (Python 3.14.11, Debian trixie), gcc and make by Debian
# version, and cmake, pytest, numpy, matplotlib and jsbsim in requirements.txt.
# JSBSim publishes no Linux arm64 wheel, so build with --platform linux/amd64.
FROM python:3.14.11-slim-trixie@sha256:6d1ef73b35eb9aa9e2e268517bc82e2e8ec7a74dbac397b46c70b020331084d0

# libc6-dev is not pinned: Debian replaces it with each security update and removes the old
# version, so an exact pin would break the build. gcc and make rarely change in a stable
# release. If an apt pin ever stops resolving, update it here in its own commit.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      gcc-14=14.2.0-19 \
      make=4.4.1-2 \
      libc6-dev

ENV CC=gcc-14 \
    MPLBACKEND=Agg \
    MPLCONFIGDIR=/tmp/matplotlib \
    PYTHONDONTWRITEBYTECODE=1

COPY requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir -r /tmp/requirements.txt

WORKDIR /work
CMD ["make", "test", "VENV_BIN=", "BUILD=build-docker"]
