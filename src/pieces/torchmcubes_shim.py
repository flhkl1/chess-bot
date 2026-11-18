"""CPU shim for torchmcubes: skimage marching cubes. The real package failed to build here (see README: CMake could not compile the CUDA compiler-id source with /usr/local/cuda-12/bin/nvcc 12.8)."""
import numpy as np
import torch
from skimage.measure import marching_cubes as _mc


def marching_cubes(vol, thresh):
    v, f, _, _ = _mc(vol.cpu().numpy().astype(np.float32), level=float(thresh))
    return torch.from_numpy(v.copy()).float(), torch.from_numpy(f.astype(np.int64))
