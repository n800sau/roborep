#!/usr/bin/env python3

# Python port of run_wmv: transcode videos under in/ to mp4 in out/.
# Files with bitrate <= BITRATE are symlinked instead of re-encoded.

import hashlib
import json
import os
import subprocess
import sys


# refuse to run if another instance is already running in this directory
self_dir = os.path.realpath(os.path.dirname(os.path.abspath(__file__)))
self_pid = os.getpid()
for pid in filter(str.isdigit, os.listdir("/proc")):
    if int(pid) == self_pid:
        continue
    try:
        if os.path.realpath(os.readlink(f"/proc/{pid}/cwd")) != self_dir:
            continue
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            cmdline = f.read()
    except OSError:
        continue
    if b"run_wmv" in cmdline:
        sys.exit(f"run_wmv is already running (pid {pid})")


def load_env(path="env"):
    cfg = {}
    if not os.path.isfile(path):
        return cfg
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            cfg[k.strip()] = v.strip()
    return cfg


cfg = load_env()

SRCEXTLIST = cfg.get("SRCEXTLIST") or "mp4 mkv mov avi"
BITRATE = int(cfg["BITRATE"])
SUFFIX = cfg.get("SUFFIX", "")
XRES = cfg.get("XRES") or None
YRES = cfg.get("YRES") or None
CROP = cfg.get("CROP") or None
ASPECT = cfg.get("ASPECT") or None
FORCE_SCALING = cfg.get("FORCE_SCALING") or ""

EXTS = {e.strip().lower() for e in SRCEXTLIST.split() if e.strip()}
if not EXTS:
    sys.exit("SRCEXTLIST is empty, nothing to do")

os.makedirs("passlog", exist_ok=True)

skip = set()
if os.path.isfile("corrupt_files.txt"):
    with open("corrupt_files.txt") as f:
        skip = {line.strip() for line in f if line.strip()}

# collect files: paths relative to in/, sorted
flist = []
for root, dirs, files in os.walk("in", followlinks=True):
    for name in files:
        if os.path.splitext(name)[1].lower().lstrip(".") in EXTS:
            flist.append(os.path.relpath(os.path.join(root, name), "in"))
flist.sort()


def probe(fn):
    """Return (width, height, bitrate_bps) of the first video stream, or Nones."""
    try:
        out = subprocess.run(
            ["ffprobe", "-v", "error",
             "-show_entries", "stream=codec_type,width,height,bit_rate:format=bit_rate",
             "-of", "json", fn],
            stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60,
        )
        data = json.loads(out.stdout)
    except Exception:
        return None, None, None
    vw = vh = None
    vbit = None
    for s in data.get("streams", []):
        if s.get("codec_type") == "video":
            vw, vh = s.get("width"), s.get("height")
            br = s.get("bit_rate")
            if br and str(br).isdigit():
                vbit = int(br)
            break
    fbit = data.get("format", {}).get("bit_rate")
    if vbit is None and fbit and str(fbit).isdigit():
        vbit = int(fbit)
    return vw, vh, vbit


def run(cmd):
    print("Running:", " ".join(cmd))
    return subprocess.run(cmd, stdin=subprocess.DEVNULL).returncode


for rel in flist:
    fn = os.path.join("in", rel)
    if fn in skip:
        print(f"corrupt, skipping {fn}")
        continue

    filename = os.path.splitext(os.path.basename(rel))[0]
    odname = os.path.join("out", os.path.dirname(rel))
    ofn = os.path.join(odname, filename + SUFFIX + ".mp4")

    print(f"PROCESSING {fn} ...")
    os.makedirs(odname, exist_ok=True)

    if os.path.exists(ofn):
        print("exists, skipping")
        continue

    vw, vh, bit = probe(fn)
    if bit is None:
        print(f'Can not determine bitrate of "{fn}"')
        continue

    kbps = bit // 1000
    if kbps > BITRATE:
        print(f"bitrate {kbps} is bigger than {BITRATE}, processing...")

        vf = []
        if CROP:
            vf.append(f"crop={CROP}")
        if ASPECT:
            vf.append(f"setdar={ASPECT}")

        forced = FORCE_SCALING not in ("", "0")
        too_big = (
            (XRES and isinstance(vw, int) and vw > int(XRES)) or
            (YRES and isinstance(vh, int) and vh > int(YRES))
        )
        if (forced or too_big) and (XRES or YRES):
            if XRES and YRES:
                vf.append(f"scale={XRES}:{YRES}:force_original_aspect_ratio=decrease")
            elif XRES:
                vf.append(f"scale={XRES}:-2")
            else:
                vf.append(f"scale=-2:{YRES}")

        passlog = os.path.join(
            "passlog",
            "run_wmv_%s_%d" % (hashlib.md5(fn.encode()).hexdigest()[:8], os.getpid()),
        )
        vopts = ["-b:v", f"{BITRATE}k",
                 "-maxrate", f"{BITRATE * 3 // 2}k",
                 "-bufsize", f"{BITRATE * 3}k"]
        if vf:
            vopts += ["-vf", ",".join(vf)]

        cmd1 = ["ffmpeg", "-y", "-i", fn] + vopts + \
               ["-pass", "1", "-passlogfile", passlog, "-an", "-f", "mp4", "/dev/null"]
        if run(cmd1) != 0:
            print(f"pass 1 failed for {fn}")
            for p in os.listdir("passlog"):
                if p.startswith(os.path.basename(passlog)):
                    os.remove(os.path.join("passlog", p))
            continue

        cmd2 = ["ffmpeg", "-y", "-i", fn] + vopts + \
               ["-pass", "2", "-passlogfile", passlog,
                "-b:a", "56k", "-ar", "44100", "-f", "mp4", ofn]
        rc = run(cmd2)
        for p in os.listdir("passlog"):
            if p.startswith(os.path.basename(passlog)):
                os.remove(os.path.join("passlog", p))
        if rc != 0:
            print(f"pass 2 failed for {fn} (rc={rc})")
    else:
        print(f"bitrate {kbps} is smaller than {BITRATE}, symlinking")
        target = os.path.relpath(fn, odname)
        os.symlink(target, ofn)

print("Finished")
