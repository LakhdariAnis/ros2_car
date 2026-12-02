#!/usr/bin/env python3
"""Build a film from a shot list.

python3 film/edit.py <shots.csv> <out.mp4> [--footage DIR]
python3 film/edit.py --selftest

Shot list header: scenario,camera,start,end,speed,caption
Camera "a+b" = two cameras side by side. Camera "title" = title card.
Standard library + ffmpeg/ffprobe only.
"""
import csv
import glob
import os
import subprocess
import sys
import tempfile

W, H, FPS = 1920, 1080, 30
BG = "0x101418"
LABEL = "Simulation (Gazebo + ROS 2)"
CAMERAS = {"follow", "top", "workshop", "printers", "dock", "office",
           "corner_nw", "corner_ne", "corner_sw", "corner_se", "map"}
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_FOOTAGE = os.path.join(HERE, "..", "ws", "recordings", "film")


class ShotError(Exception):
    pass


def find_font():
    out = subprocess.run(["fc-match", "-f", "%{file}", "sans"],
                         capture_output=True, text=True).stdout.strip()
    if not out or not os.path.exists(out):
        raise ShotError("no font found (fc-match -f '%{file}' sans gave nothing)")
    return out


def probe(path, entries):
    r = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0",
                        "-show_entries", entries, "-of", "csv=p=0", path],
                       capture_output=True, text=True)
    if r.returncode:
        raise ShotError(f"ffprobe failed on {path}: {r.stderr.strip()}")
    return r.stdout.strip()


def duration(path):
    r = subprocess.run(["ffprobe", "-v", "error", "-show_entries",
                        "format=duration", "-of", "csv=p=0", path],
                       capture_output=True, text=True)
    if r.returncode:
        raise ShotError(f"ffprobe failed on {path}: {r.stderr.strip()}")
    return float(r.stdout.strip())


def read_shots(csv_path, footage):
    """Parse and check every line before anything is rendered."""
    shots, lens = [], {}
    with open(csv_path, newline="") as f:
        for n, row in enumerate(csv.DictReader(f), start=2):
            where = f"{csv_path} line {n}"
            try:
                s = dict(scenario=row["scenario"].strip(), camera=row["camera"].strip(),
                         start=float(row["start"]), end=float(row["end"]),
                         speed=float(row["speed"]), caption=row["caption"].strip())
            except (KeyError, ValueError, AttributeError) as e:
                raise ShotError(f"{where}: bad row ({e!r})")
            if s["end"] <= s["start"] or s["speed"] <= 0:
                raise ShotError(f"{where}: need end > start and speed > 0")
            s["where"] = where
            s["files"] = []
            if s["camera"] != "title":
                for cam in s["camera"].split("+"):
                    if cam not in CAMERAS or len(s["camera"].split("+")) > 2:
                        raise ShotError(f"{where}: unknown camera '{s['camera']}'")
                    p = os.path.join(footage, s["scenario"], cam + ".mp4")
                    if not os.path.isfile(p):
                        raise ShotError(f"{where}: missing file {p}")
                    if p not in lens:
                        lens[p] = duration(p)
                    if s["end"] > lens[p] + 0.05:
                        raise ShotError(f"{where}: end {s['end']} is past the end "
                                        f"of {p} ({lens[p]:.1f} s)")
                    s["files"].append((cam, p))
            shots.append(s)
    if not shots:
        raise ShotError(f"{csv_path}: no shots")
    return shots


def esc(path):
    return path.replace("\\", "\\\\").replace(":", "\\:").replace("'", "\\'")


def text(font, tmp, name, content, size, x, y, box=False):
    p = os.path.join(tmp, name)
    with open(p, "w") as f:
        f.write(content)
    b = ":box=1:boxcolor=black@0.55:boxborderw=8" if box else ""
    return (f"drawtext=fontfile='{esc(font)}':textfile='{esc(p)}':expansion=none:"
            f"fontsize={size}:fontcolor=white:x={x}:y={y}{b}")


def build_segment(i, s, font, tmp, out):
    dur = s["end"] - s["start"]
    out_dur = dur / s["speed"]
    inputs, steps = [], []
    if s["camera"] == "title":
        inputs = ["-f", "lavfi", "-i", f"color=c={BG}:s={W}x{H}:r={FPS}:d={out_dur}"]
        lines = s["caption"].split("|")
        top = H // 2 - (90 + 64 * (len(lines) - 1)) // 2
        chain = [text(font, tmp, f"{i}_t{k}.txt", ln, 72 if k == 0 else 44,
                      "(w-text_w)/2", top + (0 if k == 0 else 90 + 64 * (k - 1))) for k, ln in enumerate(lines)]
    else:
        for cam, p in s["files"]:
            inputs += ["-ss", str(s["start"]), "-t", str(dur), "-i", p]
        prep = f"setpts=(PTS-STARTPTS)/{s['speed']},fps={FPS}"
        if len(s["files"]) == 1:
            steps.append(f"[0:v]{prep},scale={W}:{H}:force_original_aspect_ratio=decrease,"
                         f"pad={W}:{H}:(ow-iw)/2:(oh-ih)/2:color={BG}[v]")
        else:
            for k, (cam, _) in enumerate(s["files"]):
                lab = text(font, tmp, f"{i}_c{k}.txt", cam, 28, 12, (H + W // 2 * 9 // 16) // 2 - 48, box=True)
                steps.append(f"[{k}:v]{prep},scale={W//2}:{H}:force_original_aspect_ratio=decrease,"
                             f"pad={W//2}:{H}:(ow-iw)/2:(oh-ih)/2:color={BG},{lab}[h{k}]")
            steps.append("[h0][h1]hstack[v]")
        chain = []
    extra = []
    if s["caption"] and s["camera"] != "title":
        extra.append(f"drawbox=x=0:y={H-170}:w={W}:h=170:color=black@0.65:t=fill")
        extra.append(text(font, tmp, f"{i}_cap.txt", s["caption"], 46,
                          "(w-text_w)/2", H - 120))
    extra.append(text(font, tmp, f"{i}_sim.txt", LABEL, 24, "w-text_w-16", 16, box=True))
    if s["camera"] == "title":
        graph = "[0:v]" + ",".join(chain + extra)
    else:
        graph = ";".join(steps) + ";[v]" + ",".join(extra)
    cmd = ["ffmpeg", "-y", "-v", "error", *inputs, "-filter_complex", graph,
           "-an", "-t", f"{out_dur:.3f}", "-r", str(FPS), "-c:v", "libx264", "-crf", "18",
           "-preset", "fast", "-pix_fmt", "yuv420p", out]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        raise ShotError(f"{s['where']}: ffmpeg failed:\n{r.stderr[-800:]}")
    return out_dur


def build(csv_path, out_path, footage):
    font = find_font()
    shots = read_shots(csv_path, footage)
    expected = sum((s["end"] - s["start"]) / s["speed"] for s in shots)
    with tempfile.TemporaryDirectory() as tmp:
        segs = []
        for i, s in enumerate(shots):
            seg = os.path.join(tmp, f"seg{i:03d}.mp4")
            build_segment(i, s, font, tmp, seg)
            segs.append(seg)
            print(f"  shot {i + 1}/{len(shots)} done", flush=True)
        lst = os.path.join(tmp, "list.txt")
        with open(lst, "w") as f:
            f.writelines(f"file '{p}'\n" for p in segs)
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        r = subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "concat", "-safe", "0",
                            "-i", lst, "-c", "copy", "-movflags", "+faststart", out_path],
                           capture_output=True, text=True)
        if r.returncode:
            raise ShotError(f"concat failed:\n{r.stderr[-800:]}")
    got = duration(out_path)
    if abs(got - expected) > 0.5:
        raise ShotError(f"length check failed: film is {got:.1f} s, "
                        f"shot list says {expected:.1f} s")
    print(f"{out_path}: {got:.1f} s (expected {expected:.1f} s), "
          f"{probe(out_path, 'stream=width,height,r_frame_rate')}, "
          f"{os.path.getsize(out_path) / 1e6:.1f} MB")
    return got, expected


def selftest(footage):
    dirs = [d for d in sorted(glob.glob(os.path.join(footage, "*")))
            if all(os.path.isfile(os.path.join(d, c + ".mp4")) for c in ("follow", "top"))]
    if not dirs:
        raise ShotError(f"selftest: no scenario with follow.mp4 and top.mp4 in {footage}")
    scen = os.path.basename(dirs[0])
    with tempfile.TemporaryDirectory() as tmp:
        good, bad, out = (os.path.join(tmp, n) for n in ("good.csv", "bad.csv", "out.mp4"))
        head = "scenario,camera,start,end,speed,caption\n"
        with open(good, "w") as f:
            f.write(head + ",title,0,1,1,Self|test\n"
                    f"{scen},follow,0,2,1,A caption\n"
                    f"{scen},follow+top,0,4,2,\n")
        got, exp = build(good, out, footage)
        print(f"selftest check 2 passed: length {got:.1f} s matches {exp:.1f} s")
        with open(bad, "w") as f:
            f.write(head + f"{scen},follow,0,99999,1,\n")
        try:
            read_shots(bad, footage)
        except ShotError as e:
            print(f"selftest check 1 passed: bad shot list refused ({e})")
        else:
            raise ShotError("selftest: end past the video was not refused")


def main(argv):
    footage = DEFAULT_FOOTAGE
    if "--footage" in argv:
        k = argv.index("--footage")
        footage = argv[k + 1]
        del argv[k:k + 2]
    try:
        if argv[:1] == ["--selftest"]:
            selftest(footage)
            print("selftest: both checks passed")
        elif len(argv) == 2:
            build(argv[0], argv[1], footage)
        else:
            print(__doc__)
            return 2
    except ShotError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
