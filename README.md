# Stiction

How fast can a robot carry a wafer cassette when nothing clamps it?

![A robot arm carrying a wafer cassette on a two-rail fork](docs/cell.png)

A fork with two rails lifts a cassette by its side bars and moves it 0.5 m. Friction is all that keeps it in place. Move too fast and it slides. This project predicts when that happens, then tests the prediction in two physics simulators, Gazebo and Genesis. It then puts a real robot arm under the fork, one that has weight and shakes, then repeats the move hundreds of times with random friction, weight and starting position, and finally runs a whole trip: a mobile robot drives from a storage rack to a tool and unloads its cassettes.

## Results with a perfect path

Here the fork follows its planned path almost exactly, to within 0.03 mm. The distance is the furthest the cassette gets from where it started on the fork.

| Speed profile | Carry time | Friction | Hand calculation | Gazebo | Genesis | Outcome |
|---|---|---|---|---|---|---|
| Trapezoid | 0.9 s | 0.3 | 0 mm | 0 mm | 0 mm | Placed |
| Trapezoid | 0.8 s | 0.3 | 17.7 mm | 17.6 mm | 17.5 mm | Placed |
| Trapezoid | 0.7 s | 0.3 | 56.1 mm | 55.9 mm | 55.7 mm | Off target |
| S-curve | 0.95 s | 0.3 | 0.4 mm | 0.4 mm | 0.3 mm | Placed |
| Quintic | 0.95 s | 0.3 | 2.4 mm | 2.4 mm | 2.4 mm | Placed |
| Trapezoid | 0.8 s | 0.2 | 91.8 mm | 91.5 mm | 91.4 mm | **Dropped** |

The last row is the same move as the second one, with a little less friction. The cassette slides past the edge of the stand and falls. Watch it [placed](docs/placed_trapezoid_0.8s_mu0.3.mp4) and [dropped](docs/dropped_trapezoid_0.8s_mu0.2.mp4).

## Results with a simulated arm

Now an arm based on the UR10e carries the fork in Genesis. Its links have weight, its joints have torque and speed limits, and its gearboxes flex a little, so the arm shakes whenever the acceleration changes suddenly. How stiff the gearboxes are is my assumption. Friction is 0.3.

| Speed profile | Carry time | Planned peak | Actual peak | Slide, perfect path | Slide, with arm | Outcome |
|---|---|---|---|---|---|---|
| Trapezoid | 1.0 s | 2.1 m/s² | 3.9 m/s² | 0 mm | 0.2 mm | Placed |
| Trapezoid | 0.9 s | 2.6 m/s² | 5.3 m/s² | 0 mm | 1.3 mm | Placed |
| S-curve | 0.95 s | 3.0 m/s² | 3.3 m/s² | 0.3 mm | 1.4 mm | Placed |
| Trapezoid | 0.8 s | 3.3 m/s² | 7.1 m/s² | 17.5 mm | 18.0 mm | **Off target** |

The actual peak is the fork's acceleration along the carry, averaged over 10 ms.

- **Shaking raises the peak a lot, but the slide only a little.** At 0.9 s the peak doubles, yet the cassette moves just 1.3 mm, because each spike is short.
- **It can still turn a pass into a miss.** On a perfect path, the 0.8 s move stops 0.5 mm short of the back of the fork. With the arm the cassette hits it, and lands 14 mm off target.
- **In these runs the S-curve shakes the arm less.** Its peak grows by 12%.

## Random trials

Real friction is never exactly 0.3. So each motion below ran 300 times with the arm, with friction anywhere from 0.15 to 0.40, 0 to 25 wafers, and a start up to 2 mm off in each direction. Every motion got the same 300 draws.

![Landing error against friction for six motions](docs/trials.png)

| Motion | Planned peak | Failed | 95% range for the failure rate |
|---|---|---|---|
| Trapezoid, 1.0 s | 2.1 m/s² | 59 of 300 | 15 to 25% |
| S-curve, 1.2 s | 1.9 m/s² | 16 of 300 | 3.1 to 8.5% |
| Trapezoid, 1.2 s | 1.4 m/s² | 0 of 300 | 0 to 1.2% |
| Trapezoid, 1.4 s | 1.1 m/s² | 0 of 300 | 0 to 1.2% |
| S-curve, 1.4 s | 1.4 m/s² | 0 of 300 | 0 to 1.2% |
| Quintic, 1.4 s | 1.5 m/s² | 0 of 300 | 0 to 1.2% |

- **The lowest friction decides the speed.** Every failure had friction below 0.22. The slipperiest surface, at 0.15, can hold 1.47 m/s². The four motions that never failed all plan a peak of about that or less.
- **Smoother is not automatically safer.** At 1.2 s the S-curve failed 16 times and the trapezoid never did, because the S-curve needs a higher peak to cover the same distance in the same time.
- **A bad start goes straight through to the landing.** Most of the 1.6 mm typical error is just the starting error, carried along.

Two checks on this. With half the time step, the 1.2 s S-curve again fails 16 times. With a much softer arm (8 Hz) the 1.2 s trapezoid fails once in 300, and with a stiffer one (30 Hz) never.

These rates compare motions. They are not a prediction for a real factory, because the ranges are my assumptions.

## The whole job

A mobile robot carries four cassettes in boxes on a turntable. It lifts one out, puts it on the far stand, turns the table a quarter turn, and puts the next one on the near stand. [Watch the fastest one](docs/job.mp4) at double speed.

Nothing is clamped here either. Friction, the low box walls and the back of the fork are all that hold the cassettes, also while the table turns. Every move uses the quintic profile, with friction 0.3. Slide and landing error are the worse of the two moved cassettes. Until the fork reached for them, cassettes moved at most 0.08 mm in their boxes.

| Planned peak, sideways carries | Planned peak, other moves | Job time | Slide | Landing error | Outcome |
|---|---|---|---|---|---|
| 1.5 m/s² | 0.8 m/s² | 40.8 s | 0.1 mm | 0.2 mm | Placed |
| 2.5 m/s² | 0.8 m/s² | 39.9 s | 0.5 mm | 0.5 mm | Placed |
| 3.5 m/s² | 0.8 m/s² | 39.4 s | 11.7 mm | 3.2 mm | Placed |
| 4.5 m/s² | 0.8 m/s² | 39.1 s | 27.4 mm | 27.4 mm | **Off target** |
| 2.5 m/s² | 2.0 m/s² | 31.1 s | 0.5 mm | 0.5 mm | Placed |

**In this job, the other moves are the better place to save time.** Start from the second row. Carrying harder saves at most 0.8 s, and one cassette misses its target. Speeding up the other moves saves 8.8 s, and the landing barely changes. There is simply more of them: 4.6 m of other moves against 1.3 m of sideways carries. Some of those also carry a cassette, as it is lifted, pulled out from under the lid and lowered.

It still depends on friction. At 0.2 instead of 0.3, the last row misses its target by a hair, landing 5.2 mm off. Gentle pick-ups and set-downs, the lids and the table turn take the same time in every row.

## The whole trip

![The mobile robot leaving the storage rack with four closed boxes](docs/trip.png)

Now the robot also drives. It starts at the storage rack with four closed boxes on board, drives to the tool at up to 0.8 m/s, parks, and does the same job as above. Base, table and arm are one moving machine in the simulator, so braking and turning push on the cassettes too. The good trip takes 52 s, and both cassettes land within 0.2 mm. [Watch it](docs/trip.mp4).

Then I broke it, one mistake at a time. [Watch four of them](docs/mistakes.mp4).

| What goes wrong | How hard | What happens |
|---|---|---|
| Emergency stop while driving | 2 m/s² | Nothing. Friction holds |
| | 3 m/s² | Two of the four slide, up to 10 mm in their boxes. The first **lands 8.5 mm off**, and the arm gets stuck on the second |
| | 4 m/s² | All four slide, up to 13 mm. The fork runs into the first one, and the arm stops |
| Table turns too fast (normally 3 s) | 1.0 s | Nothing. Friction holds |
| | 0.9 s and 0.8 s | They slide up to 12 mm. The arm gets stuck on the second cassette |
| Robot parks in the wrong place | 5 mm | Lands 4.9 mm off, just inside the 5 mm limit |
| | 5 mm and 1 degree | **Lands 9.6 mm off** |
| Arm carries too hard (normally 1.5 m/s²) | 4.5 m/s² | **Slides and lands 29 mm off** |

- **The same limit decides driving, turning and carrying.** Friction of 0.3 can hold 2.9 m/s². By hand calculation, a table turn in 1.0 s pushes the cassettes with 2.8 m/s², and in 0.9 s with 3.5 m/s².
- **Where a box stands matters.** The robot is still turning when it brakes, so each box feels a different push. In the 3 m/s² stop, a hand calculation gives 3.3, 3.6, 2.8 and 2.5 m/s². Only the two above 2.9 slide.
- **A slide on the way shows up later.** Nothing looks wrong when the robot brakes. The trouble comes when the fork reaches for a cassette that is no longer where it should be. The fork has only 5 mm of room on each side.
- **Careful motion cannot fix bad parking.** The arm goes exactly where the plan says. It would need to measure where the tool is.

"Stuck" means the fork pushes against a shifted cassette until a joint reaches its torque limit. By then it pushes with about 400 N, while the cassette weighs only 22 N. The arm in this model feels and sees nothing before that, so a force sensor or a camera would be the first thing to add.

Two checks on this. The good trip, the 4 m/s² stop and the 0.8 s turn end the same way with half the time step. And the base weighs 5,000 kg in the model, so that it follows its path. With 2,000 or 20,000 kg, the 3 m/s² stop and the 0.9 and 1.0 s turns end the same way.

## The idea

Friction can speed the cassette up by at most μg, about 2.9 m/s² when μ = 0.3. If the fork accelerates harder than that, the cassette slides. On a perfect path mass cancels out, so a heavier cassette slides at the same point. On the arm, weight changes the shaking a little, so it can change the landing.

A smoother motion is not automatically safer. For the same distance and time, the S-curve and quintic profiles need a higher peak acceleration than the trapezoid used here. At 0.95 s both slide a little, while the trapezoid does not slide even at 0.9 s.

The 0.8 s move slides back while speeding up, then forward again while braking, and ends almost where it started. So a good final position does not prove that nothing slipped.

The 0.7 s move is worse. The cassette slides back 18 mm, hits the back of the fork, then slides 56 mm forward while braking and stays there.

![The fork under the cassette's side bars](docs/fork.png)

## How it works

| File | What it does |
|---|---|
| `design.py` | Every size, mass and friction value the physics uses |
| `motion.py` | Trapezoid, S-curve and quintic speed profiles |
| `run_gazebo.py`, `run_genesis.py` | The same transfer in each simulator |
| `robot.py`, `run_arm.py` | The arm's masses, gravity and springy joints, and the transfer it carries out |
| `job.py`, `view_job.py` | The whole job with table and boxes, and its video |
| `trip.py`, `films.py` | The whole trip with driving and mistakes, and its films |
| `trials.py`, `plot_trials.py` | The random trials and their picture |
| `score.py`, `check_score.py` | Predicts the slide, measures it and judges the landing, and a test that the scoring notices faults, also in the whole job |
| `cell/` | The robot cell in the pictures, and a check that no parts cut into each other |

The cassette is a free body. It is never attached to the fork. The physics uses only simple boxes, and the detailed models are pictures that touch nothing.

## Run it

Set up one simulator with [INSTALL.md](INSTALL.md), then:

    python transfer.py gazebo trapezoid 0.8            # one transfer
    python transfer.py gazebo trapezoid 0.8 --mu 0.2   # with less friction
    python check.py gazebo                             # rerun the table above
    python view_gazebo.py trapezoid 0.8                # video of the full cell
    python transfer.py arm trapezoid 0.8               # with the real arm (Genesis)
    python check_arm.py                                # test the arm model itself
    python check_score.py                              # test the scoring, no simulator needed
    python trials.py trapezoid 1.2                     # 300 random transfers (a few minutes)
    python job.py --accel 2.5 --other 2                # the whole job (about 2 minutes)
    python trip.py                                     # the whole trip (about 3 minutes)
    python trip.py --stop 4                            # the same with an emergency stop

`transfer.py` and `check.py` also take `genesis` and `arm`. To see a saved Genesis run, use `python view_genesis.py runs/NAME.csv`.

## Limits

- The cassette's outside size and empty weight come from a published 200 mm cassette. Friction and all other values are my assumptions.
- Arm masses, torque limits and speed limits come from Universal Robots. How much it shakes is my assumption: 15 Hz when empty in one reference pose, 13 to 14 Hz along the carry, dying out slowly (damping 0.05). I also tried 8 Hz, 30 Hz and four times the damping on the 0.8 s move. The cassette missed the target every time, by 7 to 26 mm.
- The motors follow the plan perfectly, and only the gearboxes flex. Motor control errors and joint friction are not simulated. A run fails if any joint needs more torque or speed than it has. In the tables, that happened only in the trips where the arm got stuck.
- The arm, lids and robot body cannot collide in the physics. A separate check of the planned path, about every 12 mm (30 mm while driving), found no drawn parts cutting into each other. It does not include sliding or shaking, and it could miss a brief touch between two checked positions.
- The robot drives on a flat floor and follows its path exactly. Wheels, suspension and floor joints are not simulated, so this says nothing about wheel grip or how hard the robot can really brake. The top speed matches [a real robot for 200 mm fabs](https://web.archive.org/web/2024/https://www.fabmatics.com/files/2023/04/mobile-robot-hero-fab-200-en-web.pdf). How hard it speeds up and brakes is my assumption.
- The trip starts with the boxes already on board. Taking a box off the rack and opening its latches are not simulated, and the lids move only in the pictures. So a lid cannot stop a cassette that tips.
- The shelf heights and the 900 mm loading height follow common 200 mm fab practice. The rack, the tool and the room are my own simple designs.
- The arm, the random trials, the whole job and the whole trip run in Genesis only, so no second simulator has confirmed them.
- "Placed" means standing still and flat on the stand, within 5 mm of the target and turned by less than 2 degrees. Those limits are mine.
- One friction value covers every contact in a run. Real rails, boxes and stands would each have their own.
- Nothing has been tested on real hardware.

## Licence

MIT. The UR10e arm is from Universal Robots, under the [BSD-3 licence](cell/ur10e/LICENSE).

Inspired by the mobile robot in [European patent application EP 4 663 353 A1](https://patents.google.com/patent/EP4663353A1/en).
