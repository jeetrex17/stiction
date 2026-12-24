# Install

Gazebo and Genesis need separate Python environments. You can use just one of them.

Tested on a Mac with Apple silicon. Other systems may need small changes.

## Gazebo

Install [pixi](https://pixi.sh), then run this in the project folder:

    pixi install
    pixi run python transfer.py gazebo trapezoid 0.8

Tested with Gazebo Sim 10.5.

## Genesis

Needs Python 3.12, and [ffmpeg](https://ffmpeg.org) for videos:

    python3.12 -m venv .venv
    source .venv/bin/activate
    pip install torch genesis-world==1.4.1 scipy matplotlib
    python transfer.py genesis trapezoid 0.8

## Blender (only for new pictures)

The models are already built, so you only need Blender to change them or render again. Tested with Blender 5.3.

    blender -b --factory-startup -P cell/build.py
    blender -b --factory-startup -P cell/render.py -- cell fork
    blender -b --factory-startup -P cell/clearance.py
    blender -b --factory-startup -P cell/clearance.py -- trip

`python films.py trip` and `python films.py mistakes` make the two trip films from recorded trips. They take about ten minutes each. If Blender is not in the Mac Applications folder, set `BLENDER` to its path.

## The side-by-side videos

`python both.py` draws them from recorded trips. It runs in the Genesis environment, starts Gazebo through pixi, and needs both simulators installed. It uses a font that comes with macOS.
