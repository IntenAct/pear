#!/usr/bin/env bash
# Optional, after scripts/install.sh station. Never patches the operator's SDK checkout.
set -euo pipefail
source "$(dirname "$0")/../common.sh"
python_bin=$ENVS/station/bin/python
test -x "$python_bin" || { echo "Install station first" >&2; exit 1; }
revision=d90e234ba8e408cfa964b38aa9120b3131fc9f85
src=$(mktemp -d "$WORK_DIR/src/pyAgxArm.XXXXXXXX")
trap 'rm -rf -- "$src"' EXIT
git init -q "$src"
git -C "$src" fetch --depth 1 "${PIPER_SDK_REMOTE:-https://github.com/agilexrobotics/pyAgxArm.git}" "$revision"
git -C "$src" checkout --detach "$revision"
git -C "$src" apply "$INSTALL_DIR/piper/pyagxarm-firmware-fps.patch"
# The station may already have both build tools (including in an offline installation).
build_options=()
if "$python_bin" -c 'import setuptools, wheel' 2>/dev/null; then
  build_options+=(--no-build-isolation)
fi
uv pip install --python "$python_bin" --no-deps --reinstall "${build_options[@]}" "$src"
"$python_bin" "$INSTALL_DIR/piper/verify_virtual.py" "$src"
"$python_bin" "$INSTALL_DIR/piper/verify_pair.py" "$src"
"$python_bin" "$INSTALL_DIR/piper/verify_pair.py" "$src" --rest
