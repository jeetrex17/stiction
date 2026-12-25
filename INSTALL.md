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
    pip install torch==2.14.0 genesis-world==1.4.1 scipy matplotlib
    python transfer.py genesis trapezoid 0.8

The last line should say `placed, slide 17.52 mm`. Keep this version of torch: with 2.16, Genesis 1.4.1 does not start. A warning that `torch.jit.script` is deprecated is harmless.

## Blender (only for new pictures)

The models are already built, so you only need Blender to change them or render again. Tested with Blender 5.3.

    blender -b --factory-startup -P cell/build.py
    blender -b --factory-startup -P cell/render.py -- cell fork
    blender -b --factory-startup -P cell/clearance.py
    blender -b --factory-startup -P cell/clearance.py -- trip
    blender -b --factory-startup -P cell/clearance.py -- job

`python films.py trip` and `python films.py mistakes` make the two trip films from recorded trips. They take about ten minutes each.

`blender -b --factory-startup -P cell/photos.py` draws the photos and moving pictures in the README. It needs three trips recorded in Genesis: `python trip.py`, the same with `--speed 1.8`, and with `--accel 4.5`.

If Blender is not in the Mac Applications folder, set `BLENDER` to its path.

## The side-by-side videos

This needs both simulators. Activate the Genesis environment, then record the seven trips in each of them:

    for trip in "" "--speed 1.8" "--stop 2.5" "--stop 2.5 --where corner" "--turn 0.8" "--park 0 5 1" "--accel 4.5"; do
        sh -c "python trip.py $trip"
        sh -c "pixi run python trip.py --gazebo $trip"
    done

Then `python both.py` draws them with Blender. All six take about an hour. It runs in the Genesis environment and uses a font that comes with macOS.

`python both.py --quick` lets the two simulators draw instead. That takes a few minutes and looks plainer. It starts Gazebo through pixi, so both simulators must be installed.

The two close calls in [DETAILS.md](DETAILS.md) come from `--stop 2.5 --where corner` and `--turn 0.9`. Add `--gazebo --square` for Gazebo's standard engine.

The friction test needs its own three recordings. The last command joins everything into `docs/demo.mp4`:

    python check_friction.py genesis
    pixi run python check_friction.py gazebo
    pixi run python check_friction.py square
    python push_film.py
    python demo.py
