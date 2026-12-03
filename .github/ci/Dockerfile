# The CI image (docs/design/pr-workflow-and-github-issues.md): ghcr.io/newslabntu/scensim-ci.
# Ubuntu 22.04 and ROS 2 Humble; of Autoware 1.5.0 only the packages this workspace's
# package.xml files name (NEWSLab's localrepo, CPU build, installed under /opt/autoware/1.5.0 as
# on a lab host, so `just build`'s default AUTOWARE_SETUP holds); every other rosdep key of the
# workspace; Rust stable and the nightly whose rustfmt `just check` and the gate use; the colcon
# plugins, just, cargo-nextest, sccache, ruff. No CARLA: carla-sys downloads its prebuilt.
#
# Built by .github/workflows/ci-image.yml with a context holding the workspace's package.xml
# files (.github/ci/package_xmls.sh), so rosdep reads the keys the pinned submodules name.
FROM ros:humble-ros-base-jammy

ARG AUTOWARE_DEB=https://github.com/NEWSLabNTU/autoware-localrepo/releases/download/1.5.0-humble-5/autoware-localrepo-1-5-0_1.5.0-5ubuntu2204cpu_all.deb
ARG AUTOWARE_DEB_SHA256=16430b5ad02412a647b7d6d955ee68049c4f7cf7523c3480a21a75999999a4d2
# what the gate's hosts run (gate.sh records colcon-cargo-ros2 and rustfmt in its line)
ARG RUST_STABLE=1.98.1
ARG RUST_NIGHTLY=nightly-2025-06-28
ARG COLCON_CARGO_ROS2=0.5.5
ARG JUST=1.50.0
ARG NEXTEST=0.9.99
ARG SCCACHE=0.10.0
ARG RUFF=0.16.10

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8

RUN apt-get update -qq && apt-get install -y -qq --no-install-recommends \
        build-essential clang libclang-dev cmake git curl wget ca-certificates zstd xz-utils \
        python3-pip python3-venv python3-colcon-common-extensions python3-vcstool \
        python3-pytest python3-yaml python3-numpy python3-scipy python3-torch \
        python3-jsonschema \
    && rm -rf /var/lib/apt/lists/*

# Autoware 1.5.0: the localrepo, then only the packages the workspace depends on (the
# autoware_*/tier4_* keys of every package.xml, as package_xmls.sh lists them)
COPY autoware_keys.txt /tmp/autoware_keys.txt
RUN wget -q -O /tmp/localrepo.deb "$AUTOWARE_DEB" \
    && echo "$AUTOWARE_DEB_SHA256  /tmp/localrepo.deb" | sha256sum -c - \
    && apt-get update -qq && apt-get install -y -qq /tmp/localrepo.deb && apt-get update -qq \
    && pkgs=$(sed 's/#.*//; /^$/d; s/_/-/g; s/^/ros-humble-/; s/$/-1-5-0/' /tmp/autoware_keys.txt) \
    && apt-get install -y -qq --no-install-recommends autoware-config-1-5-0 $pkgs \
    && rm -rf /var/lib/apt/lists/* /tmp/localrepo.deb \
    && du -sm /opt/autoware/1.5.0 | awk '{print "Autoware 1.5.0 installed: "$1" MB"}'

# every other rosdep key of the workspace (SSv2's included), Autoware's keys skipped: they are
# the 1.5.0 packages above, not packages.ros.org's newer ones. Also skipped: scensim's optional
# python3-huggingface-hub-pip (`assets fetch` uses it when importable; no test does). Through
# httpx2 it brings anyio 4, whose pytest plugin needs pytest 7 and breaks every collection under
# Ubuntu's pytest 6.2.5 that loads plugins; the lab hosts do not have it either.
COPY packages/ /tmp/packages/
RUN apt-get update -qq && (rosdep update -q --rosdistro humble >/dev/null) \
    && source /opt/ros/humble/setup.bash \
    && rosdep install -y -q --rosdistro humble --from-paths /tmp/packages --ignore-src \
        --skip-keys "$(sed 's/#.*//; /^$/d' /tmp/autoware_keys.txt | paste -sd' ') python3-huggingface-hub-pip" \
    && rm -rf /var/lib/apt/lists/* /tmp/packages

ENV RUSTUP_HOME=/opt/rust/rustup CARGO_HOME=/opt/rust/cargo PATH=/opt/rust/cargo/bin:$PATH
RUN curl -sSf https://sh.rustup.rs | sh -s -- -y -q --profile minimal --default-toolchain "$RUST_STABLE" \
        -c clippy -c rustfmt \
    && rustup toolchain install --profile minimal "$RUST_NIGHTLY" -c rustfmt \
    && mv "$RUSTUP_HOME/toolchains/$RUST_NIGHTLY-x86_64-unknown-linux-gnu" \
          "$RUSTUP_HOME/toolchains/nightly-x86_64-unknown-linux-gnu" \
    && curl -sSfL "https://github.com/casey/just/releases/download/$JUST/just-$JUST-x86_64-unknown-linux-musl.tar.gz" \
        | tar -xz -C /usr/local/bin just \
    && curl -sSfL "https://get.nexte.st/$NEXTEST/linux" | tar -xz -C "$CARGO_HOME/bin" \
    && curl -sSfL "https://github.com/mozilla/sccache/releases/download/v$SCCACHE/sccache-v$SCCACHE-x86_64-unknown-linux-musl.tar.gz" \
        | tar -xz -C /usr/local/bin --strip-components=1 "sccache-v$SCCACHE-x86_64-unknown-linux-musl/sccache" \
    && chmod -R a+rwX /opt/rust

RUN python3 -m pip install -q --no-cache-dir "colcon-cargo-ros2==$COLCON_CARGO_ROS2" "ruff==$RUFF"

# pytest with its plugins autoloaded, as `just test`'s lanes that keep the user site run it: a
# plugin some install brought that this pytest cannot load fails here, not in the queue lane
RUN cd /tmp && printf 'def test_ok():\n    pass\n' > test_plugins.py \
    && python3 -m pytest -q -p no:cacheprovider test_plugins.py && rm test_plugins.py

# the queue lane runs as this user, not root (`options: --user 1001`, the hosted runner's uid,
# which owns the workspace): root passes every permission check, and scensim's tests assert
# that a fetched asset is read-only (os.access), as on a lab host
RUN useradd -m -u 1001 -s /bin/bash ci

# what the image holds, for a job's log
RUN { echo "scensim-ci: $(lsb_release -ds), ROS $ROS_DISTRO"; rustc --version; rustfmt +nightly --version; \
      just --version; cargo nextest --version | head -1; sccache --version; ruff --version; \
      python3 -c 'from importlib.metadata import version; print("colcon-cargo-ros2", version("colcon-cargo-ros2"))'; \
      python3 -c 'import torch, numpy, scipy; print("torch", torch.__version__, "numpy", numpy.__version__, "scipy", scipy.__version__)'; \
    } | tee /etc/scensim-ci-versions
