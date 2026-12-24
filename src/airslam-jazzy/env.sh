source /opt/ros/jazzy/setup.bash
airroot="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CUDA_HOME="$airroot/deps/usr/local/cuda-12.6"
airlib="$airroot/deps/usr/lib/x86_64-linux-gnu"
export PATH="$CUDA_HOME/bin:$airroot/deps/usr/src/tensorrt/bin:$PATH"
export CUDACXX="$CUDA_HOME/bin/nvcc"
export CPATH="$airroot/deps/usr/include/x86_64-linux-gnu${CPATH:+:$CPATH}"
export LD_LIBRARY_PATH="$airlib:$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"
export LIBRARY_PATH="$airlib:$CUDA_HOME/lib64:${LIBRARY_PATH:-}"
export G2O_ROOT=/opt/ros/jazzy
