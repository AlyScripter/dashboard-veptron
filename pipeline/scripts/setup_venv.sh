#!/usr/bin/env bash
# ==============================================================================
# setup_venv.sh — Setup local Python virtual environment untuk VEPTRON Pipeline
# Mendukung Linux x86_64 (NVIDIA GPU) dan NVIDIA Jetson (ARM64 / aarch64).
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PIPELINE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENV_DIR="${PIPELINE_DIR}/venv"
ARCH="$(uname -m)"

echo "=== VEPTRON Pipeline Environment Setup ==="
echo "Pipeline dir : ${PIPELINE_DIR}"
echo "Architecture : ${ARCH}"

if [ ! -d "${VENV_DIR}" ]; then
  echo "[1/3] Membuat virtual environment di ${VENV_DIR}..."
  python3 -m venv "${VENV_DIR}"
else
  echo "[1/3] Virtual environment sudah ada di ${VENV_DIR}."
fi

# shellcheck disable=SC1091
source "${VENV_DIR}/bin/activate"
python3 -m pip install --upgrade pip

echo "[2/3] Memeriksa PyTorch..."
if python3 -c "import torch; print('PyTorch:', torch.__version__, 'CUDA:', torch.cuda.is_available())" 2>/dev/null; then
  echo "PyTorch sudah terpasang."
else
  if [ "${ARCH}" = "aarch64" ]; then
    echo "PERINGATAN: Anda berjalan di Jetson (ARM64)."
    echo "Silakan pasang wheel PyTorch resmi NVIDIA JetPack terlebih dahulu sebelum menjalankan requirements.txt,"
    echo "atau gunakan Docker image: docker-compose -f pipeline/docker/docker-compose.pipeline.yml --profile jetson build"
    exit 1
  else
    echo "Memasang PyTorch (x86_64)..."
    python3 -m pip install torch torchvision
  fi
fi

echo "[3/3] Memasang dependensi pipeline/requirements.txt..."
python3 -m pip install -r "${PIPELINE_DIR}/requirements.txt"

echo "=== Setup selesai! Python: ${VENV_DIR}/bin/python3 ==="

