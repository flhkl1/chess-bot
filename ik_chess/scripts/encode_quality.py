"""Compare libx264 CRF 18 (veryfast, the render_trace default) with h264_nvenc at several cq, on the SAME frames.
Renders a chunk of a trace losslessly (x264 qp0, yuv420p), re-encodes it with each setting, reports size, encode time, PSNR, SSIM
against the lossless chunk, and writes the middle frame of each encode as a PNG for side-by-side viewing.
python scripts/encode_quality.py TRACE.npz OUTDIR START NFRAMES      (MUJOCO_GL=egl, through dibs; ffmpeg h264_nvenc uses the GPU)"""
import re, subprocess, sys, time
from pathlib import Path
sys.path.insert(0, Path(__file__).resolve().parents[1].as_posix())
from ik_chess import record

trace, out, a, n = sys.argv[1], Path(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
out.mkdir(parents=True, exist_ok=True)
ref = out / "ref_lossless.mp4"
if not ref.exists():
    record.video_codec_args = lambda crf=18, encoder=None: ["-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "0", "-preset", "ultrafast"]
    record._render_chunk((trace, list(range(a, a + n)), str(ref), "threeq", (1920, 1080), "overhead", 0, 25, True, 2, None))
cands = {"x264_crf18": ["-c:v", "libx264", "-crf", "18", "-preset", "veryfast"]}
for cq in (18, 20, 22, 24, 26, 28, 30):
    cands[f"nvenc_cq{cq}"] = ["-c:v", "h264_nvenc", "-preset", "p7", "-tune", "hq", "-rc", "vbr", "-cq", str(cq), "-b:v", "0", "-spatial-aq", "1", "-temporal-aq", "1", "-rc-lookahead", "20"]
rows = []
for name, args in cands.items():
    f = out / f"{name}.mp4"
    t = time.time()
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(ref), "-an", *args, "-pix_fmt", "yuv420p", str(f)], check=True)
    dt = time.time() - t
    r = subprocess.run(["ffmpeg", "-i", str(f), "-i", str(ref), "-lavfi", "[0:v][1:v]psnr;[0:v][1:v]ssim", "-f", "null", "-"], capture_output=True, text=True).stderr
    psnr = re.search(r"PSNR.*average:([\d.]+)", r)
    ssim = re.search(r"SSIM.*All:([\d.]+)", r)
    mb = f.stat().st_size / 1e6
    rows.append((name, mb, dt, psnr and psnr.group(1), ssim and ssim.group(1)))
    nfr = n * 2
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(f), "-vf", f"select=eq(n\\,{nfr // 2})", "-frames:v", "1", str(out / f"{name}.png")], check=True)
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(ref), "-vf", f"select=eq(n\\,{n})", "-frames:v", "1", str(out / "ref.png")], check=True)
print(f"{'encode':14s} {'MB':>7s} {'enc_s':>7s} {'PSNR':>7s} {'SSIM':>8s}")
for r in rows:
    print(f"{r[0]:14s} {r[1]:7.1f} {r[2]:7.1f} {r[3]:>7s} {r[4]:>8s}")
