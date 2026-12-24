"""The friction test as a video, docs/friction.mp4: the same push, straight and at 45 degrees, in three engines.
Run first:  python check_friction.py genesis   and   pixi run python check_friction.py gazebo   and the same with square.
Needs Blender and ffmpeg."""
import os
import subprocess
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from check_friction import END, PUSH, START, STOP, at
from design import FRICTION, G, MASS
from films import BLENDER

SLOWDOWN, FPS, HOLD, FOLDER = 10, 24, 6, "runs/push"
ENGINES = {"square": "Gazebo (DART)", "gazebo": "Gazebo (Bullet)", "genesis": "Genesis"}
PUSHES = {0: "pushed straight", 45: "pushed at 45°"}
FONTS = {size: ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", size) for size in (34, 36, 44, 56)}
RED, GREY, DARK, YELLOW = (255, 120, 100), (170, 175, 185), (24, 26, 30), (255, 205, 90)


def by_hand():
    """How far it should slide in mm: while it is pushed, and then until friction has stopped it."""
    speed = max(0, PUSH - FRICTION * G) * (END - START)
    assert END + speed / (FRICTION * G) < STOP, "the recording ends before the cassette stops"
    return speed * (END - START) / 2 * 1000, speed ** 2 / (2 * FRICTION * G) * 1000


def label(pen, place, text, size, fill="white"):
    """Text ending at `place`, on a dark box so that it also reads on the white cassette."""
    left, top, right, bottom = pen.textbbox(place, text, font=FONTS[size], anchor="rm")
    pen.rectangle((left - 10, top - 8, right + 10, bottom + 8), fill=DARK)
    pen.text(place, text, font=FONTS[size], fill=fill, anchor="rm")


if __name__ == "__main__":
    paths = {(engine, degrees): np.load(f"runs/push_{engine}_{degrees}.npy") for engine in ENGINES for degrees in PUSHES}
    times = np.arange(START - .02, STOP, 1 / FPS / SLOWDOWN)
    last = f"{FOLDER}/genesis_45/{len(times) - 1:05d}.png"                  # Blender draws this picture last
    newest = max(os.path.getmtime(f) for f in ["cell/push.py", *[f"runs/push_{engine}_{degrees}.npy" for engine, degrees in paths]])
    if not os.path.exists(last) or os.path.getmtime(last) < newest:
        subprocess.run([BLENDER, "-b", "--factory-startup", "--python-exit-code", "1", "-P", "cell/push.py", "--", FOLDER, str(SLOWDOWN)],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    video = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "docs/friction.mp4"], stdin=subprocess.PIPE)
    pushed, coasted = by_hand()
    start = (f"The same push of {MASS * PUSH:.1f} N for {END - START:.1f} s, on a flat floor with friction {FRICTION}.",
             f"By hand, every cassette should slide {pushed:.2f} mm during the push and {coasted:.2f} mm more until it stops.")
    end = (f"By hand: {pushed:.2f} + {coasted:.2f} = {pushed + coasted:.2f} mm in every direction. DART holds too much at 45°.",
           "It limits friction in two directions separately, like a square instead of a circle.")
    for i in [*[0] * 4 * FPS, *range(len(times)), *[len(times) - 1] * HOLD * FPS]:
        page = Image.new("RGB", (1920, 1080), DARK)
        pen = ImageDraw.Draw(page)
        pen.text((24, 40), "Is friction equally strong in every direction?", font=FONTS[44], fill="white", anchor="lm")
        pen.text((1896, 40), f"{1 / SLOWDOWN:g}x speed", font=FONTS[34], fill=GREY, anchor="rm")
        for (engine, degrees), path in paths.items():
            x, y = 12 + 636 * list(ENGINES).index(engine), 136 + 412 * list(PUSHES).index(degrees)
            page.paste(Image.open(f"{FOLDER}/{engine}_{degrees}/{i:05d}.png").convert("RGB"), (x, y))
            pen.text((x + 312, 106), ENGINES[engine], font=FONTS[44], fill="white", anchor="mm")
            label(pen, (x + 610, y + 30), PUSHES[degrees], 34)
            slid = np.linalg.norm(at(path, times[i]) - at(path, START)) * 1000
            wrong = i == len(times) - 1 and abs(slid - pushed - coasted) > 1
            label(pen, (x + 610, y + 360), f"{slid:.1f} mm", 56, RED if wrong else "white")
        for k, line in enumerate(end if i == len(times) - 1 else start):
            pen.text((24, 990 + 48 * k), line, font=FONTS[36], fill=YELLOW, anchor="lm")
        video.stdin.write(page.tobytes())
    video.stdin.close()
    if video.wait():
        sys.exit("ffmpeg could not make docs/friction.mp4")
    print(f"docs/friction.mp4: by hand {pushed:.2f} + {coasted:.2f} mm")
