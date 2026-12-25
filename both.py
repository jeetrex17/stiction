"""The same trip in Gazebo and in Genesis, side by side, with the millimetres written on the picture.
  python both.py                      all six videos, docs/both_*.mp4
  python both.py too_fast stop        only these
  python both.py --quick stop         drawn by the two simulators themselves: plainer, but much faster
The motion always comes from the recordings. Blender or the simulators only draw it.
Finished shots are kept in runs/both. After changing a camera, a light or a model, empty that folder to draw them again.
Record the trips first, in both simulators:  python trip.py ...  and  pixi run python trip.py --gazebo ..."""
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from cell import layout as L
from films import BLENDER
from job import TARGETS, in_box, score
from score import on_fork
from trip import Trip, file_name
from view_trip import FPS, SIZE

NAMES = {"Gazebo": "Gazebo (Bullet)", "Genesis": "Genesis"}     # Bullet is the physics engine inside Gazebo
QUICK = "--quick" in sys.argv
RED, BLUE, GREY, DARK, YELLOW = (255, 120, 100), (110, 180, 255), (170, 175, 185), (24, 26, 30), (255, 205, 90)
LIMIT = 5                            # mm: the room beside the fork, and how far off a cassette may land
CRASH = "The fork has only 5 mm of room on each side, so it runs into the cassette"
HIDDEN = " (lids hidden in this view)"
FONTS = {size: ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", size) for size in (26, 30, 34, 38, 44, 76)}


def cases():
    """name: (options of the trip, title, shots). A shot is: view, from, to, speed, caption, what to measure on which cassette,
    and the options of another trip, if the shot comes from that one."""
    T = Trip()
    corner, dock, lid, reach, up = T.drive.starts[3], T.drive.starts[-1], T.job.lids[0][1], T.job.enters, T.job.lifts[0] + 1.5
    gone, turn = T.job.leaves, T.job.turns[0][1]
    yield "good", {}, "A good trip", [
        ("map", .2, corner, 2.5, "Drives from the storage rack to the main aisle, at up to 0.8 m/s", "box", 0),
        ("follow", corner, dock, 2, "It slows down to 0.55 m/s for each corner", "box", 0),
        ("dock", dock, lid - .2, 2, "Moves in sideways and parks at the tool", "box", 0),
        ("lid", lid - .2, lid + 1.2, .5, "The lid is only drawn, not simulated", "box", 0),
        ("under", reach[0] - .3, up, 1, "The fork has no motor and no clamp. It lifts the cassette by its side bars", "box", 0),
        ("tool", up, gone[0], 2.5, "Carries the first cassette over", "target", 0),
        ("boxes", turn - .5, turn + 3.5, 2, "The table turns a quarter in 3 s" + HIDDEN, "box", 1),
        ("carry", reach[1] - .5, gone[1], 2.5, "Carries the second cassette over", "target", 1)]
    T = Trip(speed=1.8)
    corner = T.drive.starts[1]
    yield "too_fast", dict(speed=1.8), "Takes the corners too fast: 1.24 m/s instead of 0.55", [
        ("map", .2, T.drive.starts[-1], 1.2, "Driving 2.25 times as fast makes every push 5 times as hard", "box", 0),
        ("boxes", corner + .1, corner + 1.3, .25, "In the first corner, three of the four cassettes slide" + HIDDEN, "box", 0),
        ("pickup", T.job.enters[0] - .5, T.job.lifts[0] + 1, .7, CRASH, "late", 0)]
    T, straight = Trip(stop=2.5, where="corner"), dict(stop=2.5)
    brake, before = T.drive.brake, Trip(**straight).drive.brake
    yield "stop", dict(stop=2.5, where="corner"), "Emergency stop: brakes at 2.5 m/s²", [
        ("boxes", before - .2, before + .6, .25, "On a straight, friction holds all four cassettes" + HIDDEN, "slide", 0, straight),
        ("follow", brake - 1.6, brake + 1, 1, "The same stop in a corner, while the robot is also turning", "slide", 0),
        ("boxes", brake - .2, brake + .6, .2, "Now the first cassette slides until it touches the wall of its box" + HIDDEN, "slide", 0),
        ("landing", T.job.leaves[0] - 5, T.job.leaves[0], 1.5, "The fork still fits, but the cassette lands as far off as it slid", "target", 0)]
    T = Trip(turn=.8)
    turn = T.job.turns[0][1]
    yield "fast_turn", dict(turn=.8), "Table turns too fast: 0.8 s instead of 3 s", [
        ("boxes", turn - .3, turn + 1.3, .25, "The cassettes slide in their boxes" + HIDDEN, "box", 1),
        ("pickup", T.job.enters[1] - .5, T.job.lifts[1] + 1, .7, CRASH, "late", 1)]
    T = Trip(park=(0, 5, 1))
    yield "bad_parking", dict(park=(0, 5, 1)), "Parks 5 mm and 1 degree off", [
        ("dock", T.drive.starts[-1], T.drive.time + .5, 1.5, "It looks fine. Nobody can see 5 mm from here", "park", 0),
        ("carry", T.job.enters[0] - .5, T.job.leaves[0] - 5, 2.5, "The arm repeats the same moves, from the wrong place", "target", 0),
        ("landing", T.job.leaves[0] - 5, T.job.leaves[0], 1.5, "So the cassette lands in the wrong place too", "target", 0)]
    T = Trip(accel=4.5)
    yield "rough_arm", dict(accel=4.5), "Arm carries too hard: 4.5 m/s² instead of 1.5", [
        ("carry", T.job.carries[0][0] - .5, T.job.carries[0][1], .7, "Friction cannot hold it. It slides against the fork's side and back, then forward", "fork", 0),
        ("landing", T.job.carries[0][1], T.job.leaves[0], 1, "It stayed on the fork, but it misses its target", "target", 0)]


def recording(options, simulator):
    return file_name(**options, gazebo=simulator == "Gazebo") + ".npy"


def measure(log, times, what, n, job):
    """What the live number shows, and how far off that is in mm, in one or two directions, at each time."""
    if what == "late":                                   # keep showing where it stood just before the fork came
        off = measure(log, [job.enters[n] - .002], "box", n, job)[1]
        return f"Cassette {n + 1} stood sideways by", np.repeat(off, len(times), axis=0)
    row = log[np.minimum(np.searchsorted(log[:, 0], times), len(log) - 1)]
    cassette = row[:, 20 + 7 * n:27 + 7 * n]
    if what == "box":                                    # only sideways: that decides whether the fork still fits
        return f"Cassette {n + 1}, sideways in its box", in_box(row, n)[0][:, :1]
    if what == "slide":                                  # in both directions
        return f"Cassette {n + 1}, slid in its box", in_box(row, n)[0][:, :2]
    if what == "fork":
        return f"Cassette {n + 1}, moved on the fork", on_fork(cassette, row[:, 1:4], row[:, 4:13].reshape(-1, 3, 3))[:, :2]
    if what == "park":
        return "Robot to its parking spot", (row[:, 55:57] - L.ROBOT[:2]) * 1000
    return f"Cassette {n + 1} to its target", (cassette[:, :2] - [0, TARGETS[n]]) * 1000


def verdict(result):
    words = {"placed": "placed, {:.1f} mm off", "off target": "MISSED by {:.1f} mm", "pickup failed": "pickup FAILED, arm stopped",
             "not reached": "not reached"}
    return [f"Cassette {n}: " + words.get(c["outcome"], c["outcome"]).format(c.get("place_error_mm", 0))
            for n, c in enumerate(result["cassettes"], 1)]


def graph(pen, x, y, value, i, top, seconds, line):
    """The number so far, against time. The right end is the end of the shot. line: draw the red line, for the room beside the fork?"""
    wide, high = 330, 115
    height = lambda mm: y + high * (1 - mm / top)
    pen.line((x, y, x, y + high, x + wide, y + high), fill=GREY, width=2)
    pen.text((x - 10, y + high), "0", font=FONTS[26], fill=GREY, anchor="rm")
    pen.text((x + wide, y + high + 22), f"{seconds:.1f} s", font=FONTS[26], fill=GREY, anchor="rm")
    if line:
        for k in range(0, wide, 16):
            pen.line((x + k, height(LIMIT), x + k + 8, height(LIMIT)), fill=RED, width=3)
        pen.text((x - 10, height(LIMIT)), f"{LIMIT} mm", font=FONTS[26], fill=RED, anchor="rm")
        pen.text((x - 40, y + high + 22), "red = room for the fork", font=FONTS[26], fill=RED, anchor="lm")
    else:
        pen.text((x - 10, y + 12), f"{top:.0f} mm", font=FONTS[26], fill=GREY, anchor="rm")
    if i:
        pen.line([(x + wide * k / (len(value) - 1), height(value[k])) for k in range(i + 1)], fill=BLUE, width=5, joint="curve")


def bullseye(pen, x, y, off, top):
    """The target from above. The cassette's middle, the dot, has to end up inside the red circle, 5 mm from the target's middle."""
    size = 78
    circle, (right, up) = size * LIMIT / top, size * off / top
    pen.line((x - size, y, x + size, y), fill=GREY, width=2)
    pen.line((x, y - size, x, y + size), fill=GREY, width=2)
    pen.ellipse((x - circle, y - circle, x + circle, y + circle), outline=RED, width=4)
    pen.text((x - size - 14, y - 32), "seen from above", font=FONTS[26], fill=GREY, anchor="rm")
    pen.text((x - size - 14, y), f"{LIMIT} mm circle", font=FONTS[26], fill=RED, anchor="rm")
    if max(abs(right), abs(up)) >= size:
        pen.text((x - size - 14, y + 32), "on its way", font=FONTS[26], fill=BLUE, anchor="rm")
    else:
        pen.ellipse((x + right - 9, y - up - 9, x + right + 9, y - up + 9), fill=BLUE)


def tag(pen, x, y, words, colour, anchor):
    """White words on a coloured box."""
    left, top, right, bottom = pen.textbbox((x, y), words, font=FONTS[38], anchor=anchor)
    pen.rectangle((left - 16, y - 28, right + 16, y + 28), fill=colour)
    pen.text((x, y), words, font=FONTS[38], fill="white", anchor=anchor)


def clip(name, shot, simulator):
    view, start, end, speed, *_ = shot
    return f"runs/both/{name}_{view}_{start:.2f}_{end:.2f}_{speed:g}_{simulator}{'' if QUICK else '_blender'}.mp4"


def quietly(command, **more):
    """Run a program. Show what it said only if it fails."""
    done = subprocess.run(command, capture_output=True, text=True, **more)
    if done.returncode:
        sys.exit(f"{command[0]} failed:\n{(done.stdout + done.stderr)[-2000:]}")


def draw(name, simulator, file, shot):
    """One shot of one recording, as a video without text."""
    view, start, end, speed, *_ = shot
    out = clip(name, shot, simulator)
    if os.path.exists(out) and os.path.getmtime(out) > os.path.getmtime(file):
        return
    part = out.replace(".mp4", "_part.mp4")              # it gets its real name once it is finished
    if not QUICK:
        folder = out.removesuffix(".mp4")
        quietly([BLENDER, "-b", "--factory-startup", "--python-exit-code", "1", "-P", "cell/film.py", "--", file, "frames", folder, view,
                 str(start), str(end), str(speed), *map(str, SIZE)])
        quietly(["ffmpeg", "-v", "error", "-y", "-framerate", str(FPS), "-i", f"{folder}/%05d.png", "-crf", "10", "-pix_fmt", "yuv420p", part])
        shutil.rmtree(folder)
    else:
        command = [sys.executable] if simulator == "Genesis" else ["pixi", "run", "python"]
        quietly([*command, "view_trip.py", file, part, view, str(start), str(end), str(speed)], env=dict(os.environ, GZ_PARTITION=f"{name}_{view}"))
    os.replace(part, out)


def pictures(path):
    data = subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], check=True, capture_output=True).stdout
    return np.frombuffer(data, np.uint8).reshape(-1, SIZE[1], SIZE[0], 3)


def load(options):
    """The two recordings of one trip, and its plan."""
    files = [recording(options, s) for s in NAMES]
    return files, [np.load(f) for f in files], Trip(**options)


def film(name, options, title, shots):
    main = load(options)
    sources = [load(shot[7]) if len(shot) > 7 else main for shot in shots]
    ends = [verdict(score(log, main[2].job)) for log in main[1]]
    with ThreadPoolExecutor(4 if QUICK else 3) as pool:
        list(pool.map(lambda a: draw(name, *a), [(s, f, shot) for shot, (files, *_) in zip(shots, sources) for s, f in zip(NAMES, files)]))
    video = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-crf", "24", "-pix_fmt", "yuv420p", "-movflags", "+faststart", f"docs/both_{name}.mp4"], stdin=subprocess.PIPE)
    count, before = 0, 0
    for shot, (_, logs, trip) in zip(shots, sources):
        _, start, end, speed, caption, what, n = shot[:7]
        stops = [log[(log[:, 54] > 0).argmax(), 0] if (log[:, 54] > 0).any() else np.inf for log in logs]
        times = np.arange(start, end, speed / FPS)
        panels = [pictures(clip(name, shot, s)) for s in NAMES]
        assert all(len(p) == len(times) for p in panels), f"{name}: a shot in runs/both has the wrong length"
        numbers = [measure(log, times, what, n, trip.job) for log in logs]
        values = [np.linalg.norm(off, axis=1) for _, off in numbers]
        if what == "target":                             # both sides and all shots of one landing get the same scale
            top = max(8, *[1.25 * np.linalg.norm(measure(log, [trip.job.leaves[n]], what, n, trip.job)[1]) for log in logs])
        else:
            top = max(8, *[1.25 * v.max() for v in values])
        hold = 3 * FPS if shot is shots[-1] else 0       # the result stays for 3 seconds
        for i in range(len(times) + hold):
            done, i = i >= len(times), min(i, len(times) - 1)
            page = Image.new("RGB", (1920, 1080), DARK)
            pen = ImageDraw.Draw(page)
            pen.text((40, 50), title, font=FONTS[44], fill="white", anchor="lm")
            corner = "Result of both deliveries" if done else ("Replay, " if start < before else "") + f"{speed:g}x speed"
            pen.text((1880, 50), corner, font=FONTS[34], fill=GREY, anchor="rm")
            pen.text((40, 862), caption, font=FONTS[38], fill=YELLOW, anchor="lm")
            for side, (label, off) in enumerate(numbers):
                x, value = 960 * side, values[side]
                page.paste(Image.fromarray(panels[side][i]), (x, 100))
                tag(pen, x + 36, 148, list(NAMES.values())[side], DARK, "lm")
                if times[i] >= stops[side]:
                    tag(pen, x + 924, 148, "TORQUE LIMIT: ARM STOPPED", (200, 40, 30), "rm")
                if done:
                    for j, line in enumerate(ends[side]):
                        pen.text((x + 40, 940 + 60 * j), line, font=FONTS[38], fill=RED if "FAILED" in line or "MISSED" in line else "white", anchor="lm")
                    continue
                pen.text((x + 40, 922), label, font=FONTS[30], fill="white", anchor="lm")
                pen.text((x + 40, 995), f"{value[i]:.1f} mm", font=FONTS[76], fill=RED if what in ("box", "late") and value[i] > LIMIT else "white", anchor="lm")
                if what in ("box", "slide", "fork"):
                    graph(pen, x + 590, 915, value, i, top, times[-1] - start, what == "box")
                if what == "target":
                    bullseye(pen, x + 850, 980, off[i], top)
            pen.line((960, 100, 960, 820), fill=DARK, width=6)
            video.stdin.write(page.tobytes())
            count += 1
        before = end if len(shot) == 7 else before
    video.stdin.close()
    if video.wait():
        sys.exit(f"ffmpeg could not make docs/both_{name}.mp4")
    print(f"docs/both_{name}.mp4: {count / FPS:.0f} s   Gazebo {ends[0]}   Genesis {ends[1]}", flush=True)


if __name__ == "__main__":
    os.makedirs("runs/both", exist_ok=True)
    for case in cases():
        if case[0] in sys.argv[1:] or not set(sys.argv[1:]) - {"--quick"}:
            film(*case)
