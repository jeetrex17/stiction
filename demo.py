"""One video that tells the whole story, docs/demo.mp4. It joins the videos that both.py and push_film.py made, with a few title pages."""
import os
import subprocess
from PIL import Image, ImageDraw, ImageFont

FPS, FOLDER = 24, "runs/demo"
STORY = [   # a video in docs/, or a title page: seconds, heading, lines
    (8, "Will the cassette stay on the fork?", [
        "A robot brings four boxes of wafers to a machine and loads two cassettes.",
        "My fork has no clamp. Friction keeps a cassette still.",
        "Once it slides, only the fork and the walls of its box can stop it.",
        "The motion is simulated, with an assumed friction of 0.3. The lids are only drawn."]),
    "both_good",
    (8, "Now break it, one mistake at a time", [
        "In the box: more than 5 mm sideways, and the fork no longer fits.",
        "On the stand: it must settle less than 5 mm from its target. I chose that limit."]),
    "both_stop", "both_fast_turn", "both_bad_parking", "both_rough_arm",
    (8, "Can the simulators be trusted?", [
        "Gazebo's standard engine, DART, disagreed with Genesis twice:",
        "in the emergency stop in a corner, and in a table turn of 0.9 s.",
        "Both times its cassettes slid less.",
        "So I tested friction alone: one cassette, pushed across a flat floor."]),
    "friction",
    (11, "What this shows", [
        "On a level fork, friction of 0.3 holds up to about 2.9 m/s².",
        "A stop that is safe on a straight can be too hard in a corner.",
        "A small slide sideways can block the next pickup.",
        "A cassette can stay on the fork and still miss its target.",
        "Test the simulator first. With Bullet instead of DART, both cases matched Genesis."])]


def page(seconds, heading, lines, path):
    """A title page as a short video."""
    font = lambda size: ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", size)
    im = Image.new("RGB", (1920, 1080), (24, 26, 30))
    pen = ImageDraw.Draw(im)
    pen.text((160, 400), heading, font=font(80), fill="white", anchor="lm")
    for k, line in enumerate(lines):
        pen.text((160, 530 + 78 * k), line, font=font(44), fill=(255, 205, 90), anchor="lm")
    im.save(path + ".png")
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-loop", "1", "-framerate", str(FPS), "-t", str(seconds), "-i", path + ".png",
                    "-crf", "18", "-pix_fmt", "yuv420p", path], check=True)


if __name__ == "__main__":
    os.makedirs(FOLDER, exist_ok=True)
    files = []
    for n, part in enumerate(STORY):
        files.append(f"docs/{part}.mp4" if isinstance(part, str) else f"{FOLDER}/{n}.mp4")
        if not isinstance(part, str):
            page(*part, files[-1])
    join = "".join(f"[{n}:v]setsar=1,fps={FPS}[v{n}];" for n in range(len(files))) + "".join(f"[v{n}]" for n in range(len(files)))
    subprocess.run(["ffmpeg", "-v", "error", "-y", *[a for f in files for a in ("-i", f)], "-filter_complex", f"{join}concat=n={len(files)}[out]",
                    "-map", "[out]", "-crf", "23.1", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "docs/demo.mp4"], check=True)
    seconds = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", "docs/demo.mp4"], capture_output=True, text=True).stdout
    print(f"docs/demo.mp4: {float(seconds):.0f} s")
