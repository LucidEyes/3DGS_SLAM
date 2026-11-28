#!/usr/bin/env bash
# Run from an existing user-owned Conda installation. No sudo is used.
set -eo pipefail
GS_INSTALL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$GS_INSTALL_ROOT"
mkdir -p .deployment/logs .deployment/conda-pkgs .deployment/tmp .envs
export CONDA_PKGS_DIRS="$GS_INSTALL_ROOT/.deployment/conda-pkgs"
export TMPDIR="$GS_INSTALL_ROOT/.deployment/tmp"
GS_CONDA_COMMAND="${CONDA_EXE:-$(command -v conda)}"
if [[ ! -x "$GS_CONDA_COMMAND" ]]; then
  echo "Activate your user-owned Conda installation first." >&2
  exit 2
fi
if [[ ! -f .envs/gs-humble/conda-meta/history ]]; then
  "$GS_CONDA_COMMAND" create --prefix "$GS_INSTALL_ROOT/.envs/gs-humble" --file deployment/server/install/locks/server-conda-linux-64.explicit.txt --yes
fi
source deployment/server/env/activate.sh
python -m pip install --no-cache-dir -c deployment/server/install/locks/server-pip-constraints.txt torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu128
python -m pip install --no-cache-dir -c deployment/server/install/locks/server-pip-constraints.txt -r deployment/server/install/requirements-runtime.txt
if [[ ! -x "$CUDA_HOME/bin/nvcc" ]]; then
  echo "CUDA 12.8 nvcc not found. Set CUDA_HOME to a user-owned CUDA 12.8 toolkit." >&2
  exit 2
fi
python -m pip install --no-build-isolation --no-deps ./MonoGS/submodules/simple-knn ./MonoGS/submodules/diff-gaussian-rasterization
python deployment/shared/install/install_bridge.py
python deployment/server/install/install_unidepth_runtime.py
python deployment/server/install/download_model.py
python -m pip check
"$GS_CONDA_COMMAND" list --prefix "$GS_ENV_PREFIX" --explicit > .deployment/conda-explicit.txt
python -m pip freeze > .deployment/pip-freeze.txt
echo "Installation complete. See docs/双端在线SLAM部署操作手册.md for verification and startup."
