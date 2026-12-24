"""The same trip in Gazebo and in Genesis, side by side, with the millimetres written on the picture.
  python both.py                      all six videos, docs/both_*.mp4
  python both.py too_fast stop        only these
Record the trips first, in both simulators:  python trip.py ...  and  pixi run python trip.py --gazebo ..."""
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from job import TARGETS, in_box, score
from score import on_fork
from trip import Trip
from view_trip import FPS, SIZE

NAMES = "Gazebo", "Genesis"
CRASH = "The fork has only 5 mm of room on each side, so it runs into the cassette"
FONTS = {size: ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", size) for size in (30, 36, 44)}


def cases():
    """name: (options of the trip, title, shots). A shot is: view, from, to, speed, caption, what to measure on which cassette."""
    T = Trip()
    dock, reach, gone, turn = T.drive.starts[-1], T.job.enters, T.job.leaves, T.job.turns[0][1]
    yield "good", {}, "A good trip", [
        ("aisle", .2, dock, 1.5, "Drives from the storage rack at up to 0.8 m/s", "box", 0),
        ("dock", dock, reach[0] - .5, 2, "Parks at the tool. The first box opens", "box", 0),
        ("tool", reach[0] - .5, gone[0], 2.5, "Carries the first cassette over", "target", 0),
        ("boxes", turn - .5, turn + 3.5, 2, "The table turns a quarter in 3 s", "box", 1),
        ("tool", reach[1] - .5, gone[1], 2.5, "Carries the second cassette over", "target", 1)]
    T = Trip(speed=2.2)
    yield "too_fast", dict(speed=2.2), "Robot drives too fast: 2.2 m/s instead of 0.8", [
        ("aisle", .2, T.drive.starts[-1], .7, "The robot speeds up, brakes and turns much harder", "box", 0),
        ("boxes", .4, .8 + T.drive.up.time, .3, "Friction cannot hold the cassettes. They slide in their boxes", "box", 0),
        ("pickup", T.job.enters[0] - .5, T.job.lifts[0] + 1, .7, CRASH, "late", 0)]
    T = Trip(stop=4)
    brake = T.drive.starts[1]
    yield "stop", dict(stop=4), "Emergency stop: brakes at 4 m/s²", [
        ("aisle", .5, brake + 1.2, 1, "Driving normally, then a sudden stop", "box", 0),
        ("boxes", brake - .2, brake + .6, .2, "The robot stops. The cassettes keep going", "box", 0),
        ("pickup", T.job.enters[0] - .5, T.job.lifts[0] + 1, .7, CRASH, "late", 0)]
    T = Trip(turn=.8)
    turn = T.job.turns[0][1]
    yield "fast_turn", dict(turn=.8), "Table turns too fast: 0.8 s instead of 3 s", [
        ("boxes", turn - .3, turn + 1.3, .25, "The cassettes are thrown outward", "box", 1),
        ("pickup", T.job.enters[1] - .5, T.job.lifts[1] + 1, .7, CRASH, "late", 1)]
    T = Trip(park=(0, 5, 1))
    yield "bad_parking", dict(park=(0, 5, 1)), "Parks 5 mm and 1 degree off", [
        ("dock", T.drive.starts[-1], T.drive.time + .5, 1.5, "It looks fine. Nobody can see 5 mm from here", "box", 0),
        ("tool", T.job.enters[0] - .5, T.job.leaves[0] - 5, 2.5, "The arm moves exactly as planned, from the wrong place", "target", 0),
        ("landing", T.job.leaves[0] - 5, T.job.leaves[0], 1.5, "So the cassette lands in the wrong place too", "target", 0)]
    T = Trip(accel=4.5)
    yield "rough_arm", dict(accel=4.5), "Arm carries too hard: 4.5 m/s² instead of 1.5", [
        ("tool", T.job.carries[0][0] - .5, T.job.carries[0][1], .7, "The fork speeds up faster than friction can hold", "fork", 0),
        ("landing", T.job.carries[0][1] - .8, T.job.leaves[0], 1, "The cassette has slid along the fork", "target", 0)]


def recording(options, simulator):
    o = dict(dict(accel=1.5, turn=3, stop=0, park=(0, 0, 0), speed=.8), **options)
    name = f"runs/trip_accel{o['accel']:g}_turn{o['turn']:g}_stop{o['stop']:g}_park{'_'.join(f'{v:g}' for v in o['park'])}_mu0.3_dt0.0005"
    return name + f"_speed{o['speed']:g}" * (o["speed"] != .8) + "_gazebo" * (simulator == "Gazebo") + ".npy"


def measure(log, times, what, n, job):
    """What the live number shows: how far cassette n is from its place in the box, on the fork or on the stand."""
    if what == "late":                                   # keep showing where it stood when the fork came
        return f"Cassette {n + 1} was out of place by ", measure(log, 0 * times + job.enters[n], "box", n, job)[1]
    row = log[np.minimum(np.searchsorted(log[:, 0], times), len(log) - 1)]
    if what == "box":
        return f"Cassette {n + 1} moved in its box: ", np.linalg.norm(in_box(row, n)[0][:, :2], axis=1)
    if what == "target":
        return f"Cassette {n + 1} from its target: ", np.linalg.norm(row[:, 20 + 7 * n:22 + 7 * n] - [0, TARGETS[n]], axis=1) * 1000
    place = lambda rows: on_fork(rows[:, 20 + 7 * n:27 + 7 * n], rows[:, 1:4], rows[:, 4:13].reshape(-1, 3, 3))
    start = place(log[[np.searchsorted(log[:, 0], job.lifts[n] + 1)]])
    return f"Cassette {n + 1} slid on the fork: ", np.linalg.norm((place(row) - start)[:, :2], axis=1)


def verdict(result):
    words = {"placed": "placed, {:.1f} mm off", "off target": "OFF TARGET, {:.1f} mm off", "pickup failed": "pickup failed, ARM STOPPED",
             "not reached": "not reached"}
    return [f"Cassette {n}: " + words.get(c["outcome"], c["outcome"]).format(c.get("place_error_mm", 0))
            for n, c in enumerate(result["cassettes"], 1)]


def clip(name, k, shot, simulator):
    view, start, end, speed, *_ = shot
    return f"runs/both/{name}_{k}_{view}_{start:.2f}_{end:.2f}_{speed:g}_{simulator}.mp4"


def draw(name, simulator, file, k, shot):
    """One shot by one simulator, as a video without text."""
    view, start, end, speed, *_ = shot
    out = clip(name, k, shot, simulator)
    if os.path.exists(out) and os.path.getmtime(out) > os.path.getmtime(file):
        return
    command = [] if simulator == "Genesis" else ["pixi", "run"]
    python = sys.executable if simulator == "Genesis" else "python"
    subprocess.run(command + [python, "view_trip.py", file, out, view, str(start), str(end), str(speed)], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=dict(os.environ, GZ_PARTITION=f"{name}{k}"))


def pictures(path):
    data = subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], check=True, capture_output=True).stdout
    return np.frombuffer(data, np.uint8).reshape(-1, SIZE[1], SIZE[0], 3)


def film(name, options, title, shots):
    files = [recording(options, s) for s in NAMES]
    logs = [np.load(f) for f in files]
    trip = Trip(**options)
    ends = [verdict(score(log, trip.job)) for log in logs]
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(lambda a: draw(name, *a), [(s, f, k, shot) for k, shot in enumerate(shots) for s, f in zip(NAMES, files)]))
    video = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-crf", "24", "-pix_fmt", "yuv420p", "-movflags", "+faststart", f"docs/both_{name}.mp4"], stdin=subprocess.PIPE)
    count = 0
    for k, shot in enumerate(shots):
        _, start, end, speed, caption, what, n = shot
        times = np.arange(start, end, speed / FPS)
        panels = [pictures(clip(name, k, shot, s)) for s in NAMES]
        numbers = [measure(log, times, what, n, trip.job) for log in logs]
        for i in [*range(len(times)), *[len(times) - 1] * (3 * FPS if k == len(shots) - 1 else 0)]:
            page = Image.new("RGB", (1920, 1080), (24, 26, 30))
            pen = ImageDraw.Draw(page)
            pen.text((40, 50), title, font=FONTS[44], fill="white", anchor="lm")
            pen.text((1880, 50), f"{speed:g}x speed", font=FONTS[30], fill=(170, 175, 185), anchor="rm")
            for side, (simulator, panel, (label, value), end_words) in enumerate(zip(NAMES, panels, numbers, ends)):
                x = 960 * side
                page.paste(Image.fromarray(panel[min(i, len(panel) - 1)]), (x, 100))
                pen.rectangle((x + 20, 120, x + 200, 172), fill=(24, 26, 30))
                pen.text((x + 110, 146), simulator, font=FONTS[36], fill="white", anchor="mm")
                last = i == len(times) - 1 and k == len(shots) - 1
                lines = end_words if last else [f"{label}{value[i]:.1f} mm"]
                for j, line in enumerate(lines):
                    bad = "STOPPED" in line or "OFF" in line
                    pen.text((x + 40, 930 + 50 * j), line, font=FONTS[36], fill=(255, 120, 100) if bad else "white", anchor="lm")
            pen.line((960, 100, 960, 820), fill=(24, 26, 30), width=6)
            pen.text((40, 862), caption, font=FONTS[36], fill=(255, 205, 90), anchor="lm")
            video.stdin.write(page.tobytes())
            count += 1
    video.stdin.close()
    video.wait()
    print(f"docs/both_{name}.mp4: {count / FPS:.0f} s   Gazebo {ends[0]}   Genesis {ends[1]}", flush=True)


if __name__ == "__main__":
    os.makedirs("runs/both", exist_ok=True)
    for case in cases():
        if case[0] in sys.argv[1:] or len(sys.argv) == 1:
            film(*case)
