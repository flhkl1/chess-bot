# Survey: synthetic-render chess recognition (image-to-3D, prior work, data sources)

Compiled with web search on 2026-11-09. "Unverified" means we did not see the number on a page we opened.

## 1. Image-to-3D models (what each needs; our laptop GPU has 8 GB)

| Model | What it does | GPU memory (official) | Licence | Hosted demo |
|---|---|---|---|---|
| [SAM 3D Objects](https://github.com/facebookresearch/sam-3d-objects) | 3D shape, texture, layout from one masked image | [setup.md](https://github.com/facebookresearch/sam-3d-objects/blob/main/doc/setup.md): "at least 32 Gb of VRAM". Does not fit. | [SAM License](https://github.com/facebookresearch/sam-3d-objects/blob/main/LICENSE) (research and commercial use; no military use) | Meta [web demo](https://www.aidemos.meta.com/segment-anything/editor/convert-image-to-3d); community Spaces; [checkpoints gated](https://huggingface.co/facebook/sam-3d-objects) |
| [TRELLIS](https://github.com/microsoft/TRELLIS) | image to 3D asset | "at least 16GB" | MIT (some submodules differ) | [Space](https://huggingface.co/spaces/Microsoft/TRELLIS) |
| [TRELLIS.2](https://github.com/microsoft/TRELLIS.2) | newer version | "at least 24GB" | MIT (nvdiffrast/nvdiffrec differ) | [Space](https://huggingface.co/spaces/microsoft/TRELLIS.2) |
| [Hunyuan3D-2 / 2-mini](https://github.com/Tencent-Hunyuan/Hunyuan3D-2) | image to shape, plus texture | 6 GB shape only, 16 GB shape+texture (2-mini figure unverified) | [Tencent licence](https://github.com/Tencent-Hunyuan/Hunyuan3D-2/blob/main/LICENSE): excludes EU, UK, South Korea; outputs may not be used to improve other AI models | [Space](https://huggingface.co/spaces/tencent/Hunyuan3D-2) |
| [Hunyuan3D-2.1](https://github.com/Tencent-Hunyuan/Hunyuan3D-2.1) | higher quality | 10 GB shape, 21 GB texture, 29 GB both | licence file not read (unverified) | [Space](https://huggingface.co/spaces/tencent/Hunyuan3D-2.1) |
| [TripoSR](https://github.com/VAST-AI-Research/TripoSR) | fast single-image reconstruction | "about 6GB VRAM for a single image input" | MIT | [Space](https://huggingface.co/spaces/stabilityai/TripoSR) |
| [Stable Fast 3D](https://github.com/Stability-AI/stable-fast-3d) | fast textured mesh | "about 6GB VRAM" | [Stability Community Licence](https://huggingface.co/stabilityai/stable-fast-3d) (free up to US$1M revenue; gated) | [Space](https://huggingface.co/spaces/stabilityai/stable-fast-3d) |
| [InstantMesh](https://github.com/TencentARC/InstantMesh) | image to mesh via multi-view | no figure (unverified) | Apache-2.0 | [Space](https://huggingface.co/spaces/TencentARC/InstantMesh) |

On the documented numbers only TripoSR, SF3D and Hunyuan3D-2 (shape only) fit in 8 GB; the rest need a hosted Space or a remote GPU.

## 2. Prior work on synthetic chess recognition

- **chesscog** ([arXiv 2104.14963](https://arxiv.org/abs/2104.14963), [repo](https://github.com/georg-wolflein/chesscog), MIT). 4888 rendered positions (90/3/7 split). Rendered test set: 0.23% per-square error, 93.86% of boards exactly right. Transfer to a new set: 99.83% per-square after fine-tuning on two photos of the starting position; without fine-tuning it misclassified 9.33 squares per board on average.
- **ChessReD** ([arXiv 2310.04086](https://arxiv.org/abs/2310.04086), [data](https://data.4tu.nl/datasets/99b5c721-280b-450b-b058-b2900b69a90f), CC BY-NC-SA 4.0 per the 4TU record). 10,800 real phone photos, 100 games, 60/20/20 split by game. ChessReD2K = 2,078 images of 20 games with boxes and corners. On the test set the paper reports chesscog at 2.30% of boards fully right and the authors' ResNeXt at 15.26%. This is the synthetic-to-real gap: chesscog's synthetic training did not transfer to phone photos.
- **Unsupervised domain adaptation for chessboard recognition** ([arXiv 2410.15206](https://arxiv.org/abs/2410.15206)): Blender renders plus domain-adversarial training lose only about 3% against a target-trained upper bound (from the abstract).
- [Kaggle Chess Positions mirror](https://huggingface.co/datasets/smallchess/kaggle-chess-positions): 100k synthetic 2D boards, CC0 (assets from Chess.com; check provenance). [Zenodo piece-classification set](https://zenodo.org/records/6656212): 181x181 piece images from four sets.

## 3. Sources of images, 3D models and licences

| Source | Licence |
|---|---|
| [Poly Haven](https://polyhaven.com/license) HDRIs and textures (what we used) | CC0 |
| [Roboflow Universe chess datasets](https://universe.roboflow.com/london-south-bank-university/chess-pieces-detection-0ikcb) | per dataset (some CC BY 4.0, some public domain); check each page |
| Wikimedia Commons Cburnett piece SVGs | multi-licence (BSD, CC-BY-SA 3.0, GFDL, GPL); credit Cburnett |
| [PSX Chess Set](https://puszke.itch.io/psx-chess-set), [LowPoly Chess Set](https://nailfighter.itch.io/lowpoly-chess-set) (itch.io) | CC0 |
| CGTrader / RenderHub / 3DExport free sets | custom "royalty free" terms, not CC0 (one labelled "no AI") |
| Sketchfab | per model; filter by CC0 / CC-BY |
| Kaggle single-piece image sets, Kenney, Quaternius, Smithsonian | unverified |

## What we took from this

- A CC0 chess-set mesh or a revolved profile removes the VRAM and licence problems. We use revolved profiles (see README).
- The domain gap is the real risk: chesscog's synthetic training did not transfer to ChessReD photos by itself. Our answer is much wider randomisation (colours, textures, lenses, lighting, occluders) and a whole-board network that sees context, measured zero-shot on ChessReD2K.
