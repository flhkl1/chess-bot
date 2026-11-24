"""Sample frames from public LeRobot chess recordings on Hugging Face (all Apache-2.0 unless the card says otherwise).
For each dataset and camera, download up to N episode videos spread across the recording and save the first and last
frame of each (the arm is home then, so the board is least occluded).
Usage: fetch_lerobot.py <out dir> <ds list file> [--n-episodes 3] [--ss 0.3]
Output: <out>/<owner>__<name>/<camera>__ep<k>_{first,last}.jpg and <out>/frames.jsonl (provenance rows)."""
import sys, json, os, re, argparse, pathlib, tempfile, shutil
import av
from huggingface_hub import HfApi, hf_hub_download

def grab(path, which, ss):
    with av.open(path) as c:
        s = c.streams.video[0]; s.thread_count = 1
        dur = float(s.duration * s.time_base) if s.duration else float(c.duration) / 1e6
        t = ss if which == 'first' else max(dur - ss, 0) if which == 'last' else float(which) * dur  # which: first | last | fraction
        c.seek(int(t / s.time_base), stream=s, backward=True)
        best = None
        for fr in c.decode(s):
            best = fr
            if fr.time is not None and fr.time >= t: break
        return best.to_ndarray(format='bgr24') if best is not None else None

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('dslist')
    ap.add_argument('--n-episodes', type=int, default=3); ap.add_argument('--shard', default='0/1'); ap.add_argument('--fracs', default='first,0.25,0.5,0.75,last'); ap.add_argument('--ss', type=float, default=0.3)
    a = ap.parse_args()
    import cv2
    global FRACS; FRACS = a.fracs.split(','); sh, nsh = map(int, a.shard.split('/'))
    out = pathlib.Path(a.out); out.mkdir(parents=True, exist_ok=True)
    api = HfApi(); log = open(out / f'frames_{os.getpid()}.jsonl', 'a')
    for rid in [l.strip() for i, l in enumerate(x for x in open(a.dslist) if x.strip()) if i % nsh == sh]:
        d = out / rid.replace('/', '__')
        if (d / '.done').exists(): continue
        try:
            info = api.dataset_info(rid, files_metadata=False)
            lic = next((t.split(':', 1)[1] for t in info.tags if t.startswith('license:')), 'unknown')
            vids = sorted(f.path for f in api.list_repo_tree(rid, repo_type='dataset', recursive=True) if f.path.endswith('.mp4'))
            bycam = {}
            for p in vids:
                m = re.search(r'observation\.images\.([^/]+)', p) or re.search(r'videos/([^/]+)/', p)
                bycam.setdefault(m.group(1) if m else 'cam', []).append(p)
            d.mkdir(exist_ok=True)
            for cam, ps in bycam.items():
                k = a.n_episodes; idx = sorted({int(i * (len(ps) - 1) / max(k - 1, 1)) for i in range(k)}) if len(ps) > 1 else [0]
                for j in idx:
                    p = ps[j]
                    if p.endswith('.mp4') and 'file-' in p: pass
                    tmp = tempfile.mkdtemp(dir=os.path.expanduser('~/.cache/claude-scratch/percep-data'))
                    try:
                        lp = hf_hub_download(rid, p, repo_type='dataset', local_dir=tmp)
                        for which in FRACS:
                            im = grab(lp, which, a.ss)
                            if im is None: continue
                            fn = f'{cam}__ep{j:04d}_{which}.jpg'
                            cv2.imwrite(str(d / fn), im, [cv2.IMWRITE_JPEG_QUALITY, 92])
                            log.write(json.dumps(dict(dataset=rid, camera=cam, video=p, which=which, file=f'{d.name}/{fn}', licence=lic,
                                                      url=f'https://huggingface.co/datasets/{rid}', author=rid.split('/')[0], W=im.shape[1], H=im.shape[0])) + '\n'); log.flush()
                    except Exception as e:
                        print('ERR', rid, p, repr(e)[:150], flush=True)
                    finally:
                        shutil.rmtree(tmp, ignore_errors=True)
            (d / '.done').write_text('1')
            print('done', rid, flush=True)
        except Exception as e:
            print('ERR', rid, repr(e)[:200], flush=True)
main()
