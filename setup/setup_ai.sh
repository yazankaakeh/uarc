#!/usr/bin/env bash
# Optional AI pipeline: venv (with ROS system packages visible) + PyTorch (CUDA if available) + ultralytics.
# Does NOT download any model weights. Place a nano model manually in ~/uarc_ws/models/.
source "$(dirname "$0")/common.sh"
require_ubuntu_2404; require_not_root
VENV="${UARC_WS}/.venv"
[[ -d "$VENV" ]] || python3 -m venv --system-site-packages "$VENV"
"$VENV/bin/pip" install -q --upgrade pip
if nvidia-smi &>/dev/null; then
  log "GPU visible in WSL -> installing CUDA build of PyTorch (cu128 wheels)"
  "$VENV/bin/pip" install -q torch torchvision --index-url https://download.pytorch.org/whl/cu128
else
  warn "No GPU visible -> CPU PyTorch"
  "$VENV/bin/pip" install -q torch torchvision --index-url https://download.pytorch.org/whl/cpu
fi
"$VENV/bin/pip" install -q ultralytics "numpy<2"
"$VENV/bin/python" - <<'PY'
import torch, cv2
print("torch", torch.__version__, "cuda", torch.cuda.is_available(),
      torch.cuda.get_device_name(0) if torch.cuda.is_available() else "-")
if torch.cuda.is_available():
    free, total = torch.cuda.mem_get_info(); print(f"VRAM free {free/2**30:.2f} / {total/2**30:.2f} GiB")
    x = torch.randn(2048, 2048, device="cuda"); print("matmul ok", float((x @ x).sum()) != 0)
print("opencv", cv2.__version__)
PY
mkdir -p "${UARC_WS}/models"
ok "AI venv ready: source ${VENV}/bin/activate  (ROS still sourced normally)"
setup_log "setup_ai.sh OK"
