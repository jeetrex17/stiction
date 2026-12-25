"""Make the two films in docs/ from recorded trips. Needs Blender and ffmpeg.
  python films.py trip        the good trip
  python films.py mistakes    four things that go wrong
Record the trips first:  python trip.py   and with  --stop 2.5 --where corner,  --turn 0.8,  --park 0 5 1,  --accel 4.5"""
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from glob import glob
from PIL import Image, ImageDraw, ImageFont

BLENDER = os.environ.get("BLENDER", "/Applications/Blender.app/Contents/MacOS/Blender")


def log(accel="1.5", turn="3", stop="0", park="0_0_0", more=""):
    return f"runs/trip_accel{accel}_turn{turn}_stop{stop}_park{park}_mu0.3_dt0.0005{more}.npy"


FILMS = {   # recording, view, from and to in seconds, speed, caption
    "trip": [
        (log(), "map", 0.2, 11.5, 2.5, "Drives from the storage rack to the main aisle. Top speed 0.8 m/s"),
        (log(), "follow", 11.5, 18.8, 2, "Slows down for each corner, then drives up to the tool"),
        (log(), "dock", 18.8, 27.0, 2, "Moves in sideways and parks. The suction arm opens the first box"),
        (log(), "tool", 27.0, 41.4, 2.5, "The arm carries a cassette over. Only friction and the back of the fork hold it (tool hidden)"),
        (log(), "boxes", 44.2, 49.8, 2, "The table turns a quarter, to bring the next box round (lids hidden here)"),
        (log(), "tool", 50.4, 65.2, 2.5, "The second one goes to the other load position. Both land within 0.3 mm of the target")],
    "mistakes": [
        (log(stop="2.5", more="_corner"), "boxes", 12.8, 14.3, .4, "1. Emergency stop in a corner, 2.5 m/s². The first cassette slides in its box"),
        (log(stop="2.5", more="_corner"), "landing", 37.0, 41.6, 1.5, "So it also lands 7 mm off. The limit is 5"),
        (log(turn="0.8"), "boxes", 45.4, 47.2, .4, "2. The table turns in 0.8 s instead of 3 s"),
        (log(turn="0.8"), "tool", 47.0, 49.8, 1, "The next cassette has moved in its box. The fork runs into it, and the arm has to stop"),
        (log(park="0_5_1"), "landing", 34.8, 39.4, 1.5, "3. Parks 5 mm and 1 degree off. The cassette lands 9.6 mm off. The limit is 5"),
        (log(accel="4.5"), "landing", 33.3, 36.8, .7, "4. The arm carries too hard, 4.5 m/s². The cassette slides and lands 28 mm off")],
}


def shoot(number, shot, folder):
    file, view, start, end, speed, caption = shot
    here = f"{folder}/{number}"
    os.makedirs(here, exist_ok=True)
    subprocess.run([BLENDER, "-b", "--factory-startup", "-P", "cell/film.py", "--", file, "frames", here, view,
                    str(start), str(end), str(speed)], check=True, stdout=subprocess.DEVNULL)
    font, small = (ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", s) for s in (30, 22))
    for name in sorted(glob(f"{here}/?????.png")):
        im = Image.open(name).convert("RGB")
        draw = ImageDraw.Draw(im)
        draw.rectangle((0, 656, 1280, 720), fill=(25, 25, 25))
        draw.text((28, 688), caption, font=font, fill="white", anchor="lm")
        draw.text((1252, 28), f"{speed:g}x speed", font=small, fill=(60, 60, 60), anchor="rm")
        im.save(name.replace(".png", ".jpg"), quality=95)


if __name__ == "__main__":
    film = sys.argv[1]
    folder = f"runs/film_{film}"
    with ThreadPoolExecutor(3) as pool:
        list(pool.map(lambda job: shoot(*job, folder), enumerate(FILMS[film])))
    frames = [f for n in range(len(FILMS[film])) for f in sorted(glob(f"{folder}/{n}/*.jpg"))]
    with open(f"{folder}/list.txt", "w") as f:
        f.writelines(f"file '{os.path.abspath(name)}'\nduration {1 / 24}\n" for name in frames)
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "concat", "-safe", "0", "-i", f"{folder}/list.txt", "-r", "24",
                    "-c:v", "libx264", "-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart", f"docs/{film}.mp4"], check=True)
    print(f"docs/{film}.mp4: {len(frames) / 24:.0f} s")
