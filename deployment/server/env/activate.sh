# Source this file from bash: source /path/to/3DGS_SLAM/deployment/server/env/activate.sh
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "Use: source /path/to/3DGS_SLAM/deployment/server/env/activate.sh" >&2
  exit 2
fi
export GS_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
export GS_ENV_PREFIX="${GS_ENV_PREFIX:-$GS_PROJECT_ROOT/.envs/gs-humble}"
if ! declare -F conda >/dev/null; then
  if [[ -n "${CONDA_EXE:-}" ]]; then
    GS_CONDA_BASE="$("$CONDA_EXE" info --base)"
  elif command -v conda >/dev/null; then
    GS_CONDA_BASE="$(conda info --base)"
  else
    GS_CONDA_BASE="${GS_CONDA_BASE:-$HOME/miniconda3}"
  fi
  source "$GS_CONDA_BASE/etc/profile.d/conda.sh" || return
fi
conda activate "$GS_ENV_PREFIX" || return
export LD_LIBRARY_PATH="$CONDA_PREFIX/lib:${LD_LIBRARY_PATH:-}"
export PATH="$GS_PROJECT_ROOT/.deployment/bin:$PATH"
# The repository's 2024 UniDepth predates the public V2 weights. The pinned
# upstream release is isolated under .deployment, leaving the submodule intact.
export PYTHONPATH="$GS_PROJECT_ROOT/.deployment/unidepth-runtime:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
# The XML restricts DDS to loopback. Avoid adding a second lo interface via
# ROS_LOCALHOST_ONLY, which conflicts with the bridge's embedded CycloneDDS.
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$GS_PROJECT_ROOT/deployment/shared/config/cyclonedds.xml"
export TOKIO_WORKER_THREADS=2
export MPLBACKEND=Agg
export MPLCONFIGDIR="$GS_PROJECT_ROOT/.deployment/cache/matplotlib"
export XDG_CACHE_HOME="$GS_PROJECT_ROOT/.deployment/cache"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-2}"
export OPENBLAS_NUM_THREADS=2
export MKL_NUM_THREADS=2
export HF_HOME="$GS_PROJECT_ROOT/.deployment/cache/huggingface"
export TORCH_HOME="$GS_PROJECT_ROOT/.deployment/cache/torch"
export TMPDIR="$GS_PROJECT_ROOT/.deployment/tmp"
export CUDA_HOME="${CUDA_HOME:-/usr/local/cuda-12.8}"
export CUDA_DEVICE_ORDER=PCI_BUS_ID
export MAX_JOBS="${MAX_JOBS:-2}"
export TORCH_CUDA_ARCH_LIST="${TORCH_CUDA_ARCH_LIST:-8.9;12.0}"
mkdir -p "$TMPDIR"
