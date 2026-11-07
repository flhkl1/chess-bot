#!/usr/bin/env bash
# Run on the Mac: a native env for MPS training, the MuJoCo viewer and talking to the robot.
set -e
conda create -y -n chess python=3.10
eval "$(conda shell.bash hook)"; conda activate chess
pip install torch torchvision mujoco opencv-contrib-python numpy scipy pandas matplotlib tqdm pyarrow huggingface_hub chess av
pip install lerobot || echo "lerobot install failed; check its README for the extras you need (e.g. feetech for SO-101)"
brew install stockfish || echo "install stockfish manually"
python -c "import torch; print('mps', torch.backends.mps.is_available())"
