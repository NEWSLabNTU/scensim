# The TensorRT runtime the Autoware stacks run on: the version Autoware was compiled against.
#
# Sourced by the justfile, never run. Autoware 1.5.0's libautoware_tensorrt_common was built
# against TensorRT 10.8.0 and accepts a cached engine only when the plan's TensorRT version
# equals that compile-time one. The loader, though, takes libnvinfer.so.10 from whatever the
# host offers first -- on a host with CUDA 12.8's TensorRT 10.9 under /usr/local/cuda, that
# one -- so every engine is built by 10.9, rejected at the next start ("Plan was created
# with a different version of TensorRT! Current version: 10.8.0"), and rebuilt: CenterPoint
# then spends minutes building at every ego-stack start.
#
# The fix is a 10.8.0 runtime first on LD_LIBRARY_PATH for the Autoware stacks only, from
# NVIDIA's pip wheel (tensorrt-cu12-libs, which carries libnvinfer, its builder resource,
# the plugin library and the ONNX parser), extracted into a plain directory. Nothing is
# installed into the system or a Python environment. The directory is a host setting,
# AUTOWARE_TENSORRT_LIB; `just setup-tensorrt` fills it.
#
# Bump all three together when Autoware moves to a release built against another TensorRT.

SCENSIM_TENSORRT_VERSION=10.8.0
SCENSIM_TENSORRT_WHEEL=tensorrt_cu12_libs-10.8.0.43-py2.py3-none-manylinux_2_28_x86_64.whl
SCENSIM_TENSORRT_WHEEL_SHA256=aed2af55168297ebbf0de666fb2cef6bbab0dd64c516f390d406a81f8cbdbffe
SCENSIM_TENSORRT_LIBS=(
    libnvinfer.so.10
    "libnvinfer_builder_resource.so.$SCENSIM_TENSORRT_VERSION"
    libnvinfer_plugin.so.10
    libnvonnxparser.so.10
)

# Download the wheel and extract the libraries into $1. Idempotent: a complete directory is
# left alone. The wheel (3.1 GB) is downloaded beside $1 and removed afterwards.
scensim_tensorrt_setup() {
    local dir="$1"
    [ -n "$dir" ] || { echo "[setup-tensorrt] AUTOWARE_TENSORRT_LIB is empty: nothing to do" >&2; return 0; }
    if _scensim_tensorrt_complete "$dir"; then
        echo "[setup-tensorrt] TensorRT $SCENSIM_TENSORRT_VERSION already in $dir"
        return 0
    fi
    mkdir -p "$dir"
    local whl="$dir/../$SCENSIM_TENSORRT_WHEEL"
    if ! echo "$SCENSIM_TENSORRT_WHEEL_SHA256  $whl" | sha256sum -c --status 2>/dev/null; then
        echo "[setup-tensorrt] downloading $SCENSIM_TENSORRT_WHEEL (3.1 GB) from pypi.nvidia.com"
        curl -fL -# --retry 3 -o "$whl.part" "https://pypi.nvidia.com/tensorrt-cu12-libs/$SCENSIM_TENSORRT_WHEEL"
        mv "$whl.part" "$whl"
        echo "$SCENSIM_TENSORRT_WHEEL_SHA256  $whl" | sha256sum -c --status \
            || { echo "[setup-tensorrt] checksum mismatch: $whl" >&2; return 1; }
    fi
    local f members=()
    for f in "${SCENSIM_TENSORRT_LIBS[@]}"; do members+=("tensorrt_libs/$f"); done
    unzip -q -o -j "$whl" "${members[@]}" "${SCENSIM_TENSORRT_WHEEL%%-py2*}.dist-info/LICENSE.txt" -d "$dir"
    rm -f "$whl"
    _scensim_tensorrt_complete "$dir" || { echo "[setup-tensorrt] extraction incomplete in $dir" >&2; return 1; }
    echo "[setup-tensorrt] TensorRT $SCENSIM_TENSORRT_VERSION in $dir"
}

_scensim_tensorrt_complete() {
    local f
    for f in "${SCENSIM_TENSORRT_LIBS[@]}"; do [ -s "$1/$f" ] || return 1; done
}

# Put the runtime first on LD_LIBRARY_PATH of the calling shell, after the setups are
# sourced (they rewrite LD_LIBRARY_PATH). $1: the directory; empty turns it off. A missing
# or incomplete directory warns and leaves the host's TensorRT in place. Then refuses to start
# on a cached engine the loaded runtime cannot read (scensim_tensorrt_engines_check, #114), under
# $2, Autoware's data directory (default ~/autoware_data, Autoware's own data_path default).
scensim_tensorrt_source() {
    local dir="$1" data="${2:-$HOME/autoware_data}"
    if [ -z "$dir" ]; then
        echo "[just] AUTOWARE_TENSORRT_LIB is empty: the host's TensorRT, so an engine built by" \
             "another version is rebuilt at each start" >&2
    elif ! _scensim_tensorrt_complete "$dir"; then
        echo "[just] WARNING: no TensorRT $SCENSIM_TENSORRT_VERSION in $dir: on the host's TensorRT," >&2
        echo "[just]   Autoware's TensorRT nodes (CenterPoint, any TensorRT model) rebuild an engine" >&2
        echo "[just]   of another version at each start, and cannot read one of" \
             "$SCENSIM_TENSORRT_VERSION. Fill it: just setup-tensorrt" >&2
    else
        export LD_LIBRARY_PATH="$dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    fi
    scensim_tensorrt_engines_check "$data" "$(scensim_tensorrt_runtime_version)"
}

# Autoware's data directory for a recipe's arguments: the last data_path:=<dir> given (the
# recipe hands it to Autoware's launch), else ~/autoware_data.
scensim_tensorrt_data_path() {
    local a d="$HOME/autoware_data"
    for a in "$@"; do
        case "$a" in data_path:=*) d="${a#data_path:=}" ;; esac
    done
    printf '%s\n' "$d"
}

# The TensorRT version the loader picks for libnvinfer.so.10 under this shell's
# LD_LIBRARY_PATH, as x.y.z; nothing when none loads. dlopen only: no CUDA, no GPU.
scensim_tensorrt_runtime_version() {
    python3 -c '
import ctypes
try:
    v = ctypes.CDLL("libnvinfer.so.10").getInferLibVersion()
except (OSError, AttributeError):
    raise SystemExit
print(f"{v // 10000}.{v // 100 % 100}.{v % 100}")' 2>/dev/null || true
}

# Refuse a cached engine under $1 (Autoware's data directory) that the runtime $2 cannot read
# and Autoware would not rebuild (#114). autoware_tensorrt_common (0.48.0, TrtCommon::setup)
# checks a plan's TensorRT version (header bytes 24-26) against the version it was compiled
# against, SCENSIM_TENSORRT_VERSION, and rebuilds only when they differ; a plan of that version
# is deserialized by the loaded runtime, and when that is another version the load fails and
# the node never starts. A file shorter than the header cannot be read either. No file is
# touched. Every other case is Autoware's own. No runtime ($2 empty) or no directory: nothing
# to check.
scensim_tensorrt_engines_check() {
    local data="$1" runtime="$2" f size ver bad=()
    [ -n "$runtime" ] && [ -d "$data" ] || return 0
    while IFS= read -r -d '' f; do
        size=$(stat -c %s "$f")
        if [ "$size" -lt 27 ]; then
            bad+=("$f: $size bytes, shorter than a plan's header")
            continue
        fi
        ver=$(od -An -tu1 -j24 -N3 "$f" | awk '{print $1 "." $2 "." $3}')
        if [ "$ver" = "$SCENSIM_TENSORRT_VERSION" ] && [ "$runtime" != "$ver" ]; then
            bad+=("$f: built by TensorRT $ver, the loaded runtime is $runtime")
        fi
    done < <(find "$data" -type f -name '*.engine' -print0 | sort -z)
    [ ${#bad[@]} -eq 0 ] && return 0
    echo "[just] Autoware cannot read these engines and does not rebuild them (#114):" >&2
    for f in "${bad[@]}"; do echo "[just]   $f" >&2; done
    echo "[just] Run on TensorRT $SCENSIM_TENSORRT_VERSION, Autoware's: set AUTOWARE_TENSORRT_LIB" \
         "(.env) and run just setup-tensorrt. Or move the engine aside by hand, and Autoware" \
         "builds a new one with TensorRT $runtime." >&2
    return 1
}
