# Details

Everything behind the short [README](README.md): all tables, how it works, every command and every limit.

- [Results with a perfect path](#results-with-a-perfect-path)
- [Results with a simulated arm](#results-with-a-simulated-arm)
- [Random trials](#random-trials)
- [The whole job](#the-whole-job)
- [The whole trip](#the-whole-trip), [why the simulators disagreed at first](#why-the-simulators-disagreed-at-first) and [when the arm stops](#when-the-arm-stops)
- [The idea](#the-idea)
- [How it works](#how-it-works)
- [Run it](#run-it)
- [Limits](#limits)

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

The last row is the same move as the second one, with a little less friction. The cassette slides past the edge of the stand and falls. Watch it [placed](https://jeetrex17.github.io/stiction/docs/placed_trapezoid_0.8s_mu0.3.mp4) and [dropped](https://jeetrex17.github.io/stiction/docs/dropped_trapezoid_0.8s_mu0.2.mp4).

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

![The mobile robot at the tool, holding a cassette over a stand](docs/cell.png)

A mobile robot carries four cassettes in boxes on a turntable. It lifts one out, puts it on the far stand, turns the table a quarter turn, and puts the next one on the near stand. [Watch the fastest one](https://jeetrex17.github.io/stiction/docs/job.mp4) at double speed.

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

![The mobile robot coming round a corner, with the storage rack behind it](docs/trip.png)

Now the robot also drives. It starts at the storage rack with four closed boxes on board, leaves the storage bay, follows the main aisle and turns into the tool bay. That is 11 m with two corners. It drives at up to 0.8 m/s and slows down to 0.55 m/s for each corner. Then it parks and does the same job as above. Base, table and arm are one moving machine in the simulator, so braking and turning push on the cassettes too. The good trip takes 65 s.

Many fabs put their tools in [bays along a central aisle](https://sst.semiconductor-digest.com/2000/07/300-mm-fabs-fab-layout-methodology-for-future-flexibility/). I drew the smallest piece of that: one storage bay, one tool bay and the aisle between them. The aisle widths (1.9 to 2.7 m), the shape of the corners and the gentle 0.5 m/s² are my assumptions.

Then I broke it, one mistake at a time, in both simulators. The videos show Gazebo on the left and Genesis on the right, with the millimetres underneath. The motion comes from the two simulators. Blender only draws the pictures.

Two different limits happen to be 5 mm, and both are drawn in red:

- **In the box, sideways.** The fork has 5 mm of room on each side of the cassette. Most videos show only the sideways part of a slide, because that decides whether the fork still fits. The table below, and the video of the stop, give the whole slide. "Friction holds" means that no cassette moved more than 1 mm.
- **On the stand.** A cassette counts as placed when it settles less than 5 mm from its target. I chose that number.

| What goes wrong | How hard | Gazebo | Genesis | Video |
|---|---|---|---|---|
| Nothing | | Both land within 0.8 mm | Both land within 0.3 mm | [Watch](https://jeetrex17.github.io/stiction/docs/both_good.mp4) |
| Robot drives too fast (normally 0.8 m/s, and 0.55 in corners) | 1.5 m/s, and 1.04 in corners | Friction holds | The same | |
| | 1.8 m/s, and 1.24 in corners | Three of the four slide, up to 11 mm. The fork hits the first one and **the arm stops** | The same | [Watch](https://jeetrex17.github.io/stiction/docs/both_too_fast.mp4) |
| Emergency stop while driving | 2.5 m/s², on a straight | Friction holds | The same | |
| | 2.5 m/s², in a corner | Two of the four slide, up to 7.5 mm. The first **lands 7.3 mm off** | The same, up to 7.1 mm. The first **lands 7.0 mm off** | [Watch](https://jeetrex17.github.io/stiction/docs/both_stop.mp4) |
| | 4 m/s², on a straight | All four slide, 7 to 11 mm. The first **lands 6.9 mm off**, and **the arm stops** at the second | The same | |
| Table turns too fast (normally 3 s) | 1.0 s | Friction holds | The same | |
| | 0.9 s and 0.8 s | Cassettes slide 12 to 13 mm. **The arm stops** at the second one | The same, 12 mm | [Watch](https://jeetrex17.github.io/stiction/docs/both_fast_turn.mp4) |
| Robot parks in the wrong place | 5 mm too far from the tool | Lands 4.7 mm off, just inside the 5 mm limit | Lands 4.8 mm off | |
| | 5 mm along the tool, and turned 1 degree | **Lands 9.5 mm off** | **Lands 9.6 mm off** | [Watch](https://jeetrex17.github.io/stiction/docs/both_bad_parking.mp4) |
| Arm carries too hard (normally 1.5 m/s²) | 4.5 m/s² | **Slides and lands 30 mm off** | **Slides and lands 28 mm off** | [Watch](https://jeetrex17.github.io/stiction/docs/both_rough_arm.mp4) |

There are also two realistic films, drawn by Blender from the Genesis recordings: [the good trip](https://jeetrex17.github.io/stiction/docs/trip.mp4) and [four mistakes](https://jeetrex17.github.io/stiction/docs/mistakes.mp4).

- **The same limit decides driving, turning and carrying.** On a level surface, friction of 0.3 can hold 2.9 m/s². By hand calculation, a table turn in 1.0 s pushes the cassettes with 2.8 m/s², and in 0.9 s with 3.5 m/s².
- **The same stop can be safe or not.** The robot is still turning when it brakes in a corner, so each box feels a different push. In the stop at 2.5 m/s², a hand calculation gives 2.5 m/s² for every box on a straight, but 3.8, 3.1, 1.3 and 2.6 m/s² in the corner. Only the two above 2.9 slide.
- **Corners set the speed limit.** In the good trip, a hand calculation gives at most 0.75 m/s², in the corners. Twice the speed gives four times the push. So the first cassette should start to slide when the robot drives at 1.59 m/s, twice as fast as normal. At 1.5 m/s friction holds in both simulators, and at 1.7 and 1.8 m/s the arm stops in both.
- **Right at the limit, the simulators disagree.** At 1.6 m/s the first cassette should slide only 0.6 mm in the first corner by hand calculation. It slides 0.7 mm in Genesis, but 8.2 mm in Gazebo. So Genesis delivers it, and in Gazebo the arm stops. This close to the limit, almost nothing decides: with 3% less friction, the hand calculation gives 5.3 mm too. A real robot has to stay well below it. Half the time step changes neither result, so that is not the reason, and I have not found it yet.
- **A slide on the way shows up later.** Nothing looks wrong when the robot brakes. The trouble comes when the fork reaches for a cassette that is no longer where it should be. I recorded 59 trips on this route: the 12 in this table in each of three physics engines, and 23 more as checks. In their 110 pickups, the fork lifted every cassette that stood up to 4.09 mm sideways, and ran into every one that stood 8.66 mm or more. None stood in between. That fits its 5 mm of room. It is not a failure rate. A successful pickup can still land off target, because the cassette stays shifted on the fork.
- **Careful motion cannot fix bad parking.** The arm makes the planned moves, from the wrong place. It would need to measure where the tool is. The two rows differ in direction and in turn, so they do not show what the 1 degree does alone.

### Why the simulators disagreed at first

With Gazebo's standard engine, two close calls end differently from Genesis: the stop in the corner and the 0.9 s turn. The machine, plan and motors are the same, so the difference has to be in the physics.

A simple test found it. `check_friction.py` pushes a cassette on a flat floor, equally hard in four directions. By hand calculation it should slide 9.14 mm during the push, whichever way it goes. The table shows that part. [Watch it](https://jeetrex17.github.io/stiction/docs/friction.mp4): there you also see it coast another 1.42 mm, so it stops at 10.56 mm.

| Pushed at | 0° | 22.5° | 45° | 90° |
|---|---|---|---|---|
| Genesis | 9.2 mm | 9.2 mm | 9.2 mm | 9.2 mm |
| Gazebo, standard engine (DART) | 9.2 mm | 4.0 mm | **0.0 mm** | 9.2 mm |
| Gazebo, Bullet engine | 9.2 mm | 9.2 mm | 9.2 mm | 9.2 mm |

Real friction is about equally strong in every direction, like a circle. DART limits two directions separately, like a square, so along the diagonal it holds up to 41% more. Turning those two directions by 45° only moves the error: then the diagonal push slides 10.6 mm and the straight one sticks. Gazebo can also run on another engine, Bullet, whose friction is round. With it, both close calls match Genesis:

| | Gazebo with DART (`--square`) | Gazebo with Bullet | Genesis |
|---|---|---|---|
| Stop in the corner at 2.5 m/s² | Slides 1.1 mm, both placed | Slides 7.5 mm, first lands 7.3 mm off | Slides 7.1 mm, first lands 7.0 mm off |
| Turn in 0.9 s | Slides 7.7 mm, second lands 7.7 mm off | Slides 12.5 mm, arm stops at the second | Slides 12.2 mm, arm stops at the second |

DART is wrong on the dangerous side here: it calls the stop in the corner safe. So the whole trip uses Bullet. Changing the engine changes more than friction, so this is strong evidence and not a proof. And all of it still rests on a friction of 0.3, which I have not measured.

### When the arm stops

The arm stops when the fork pushes against a shifted cassette until a joint reaches its torque limit. From then on the arm holds its position. That is a rule in my model, not a real safety controller. In Genesis the fork pushes with about 400 N by then, while the cassette weighs only 22 N. The arm in this model feels and sees nothing before that, so a force sensor or a camera would be the first thing to add.

The crash itself looks different in the two simulators. When the arm stops, the cassette in Genesis has been lifted by 26 to 27 mm and tipped by 14 to 15°. After the fast drive it stays tipped, and after the fast table turn it falls back into its box. In Gazebo with Bullet it has risen about 2 mm and tipped about 1°. With DART it moves almost as in Genesis. One possible reason: in Bullet, friction for sliding up or down an upright wall comes out as 0.55 and not 0.3, because of how Gazebo passes the value on.

**So both agree that the pickup fails, but do not read the crash as a prediction** of how far a cassette tips or how hard it is hit. The boxes in the physics have low, straight walls, 52 mm above the cassette's underside. The drawn ones are taller, so a tipping cassette can even pass through the drawn wall.

Two checks on this. With half the time step, all eleven trips I repeated end the same way: seven in Genesis, three in Gazebo with Bullet, and DART's stop in the corner. One thing gets worse, though. In Gazebo with Bullet, cassettes then creep up to 1.8 mm while the robot drives gently, where friction should hold them. With the normal step it is at most 0.8 mm in the good trip. I have not found out why.

The base weighs 5,000 kg in the model, so that it follows its path. With 2,000 or 20,000 kg in Genesis, the stop in the corner and the 0.9 and 1.0 s turns end the same way.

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
| `trip.py` | The whole trip with driving and mistakes, in either simulator |
| `both.py` | The side-by-side videos, drawn by Blender |
| `view_trip.py` | One shot drawn by the simulator that recorded it, for a quick look |
| `push_film.py`, `demo.py` | The friction test as a video, and one video that tells the whole story |
| `films.py`, `cell/photos.py` | The realistic films, and the photos in the README, drawn by Blender |
| `trials.py`, `plot_trials.py` | The random trials and their picture |
| `check_friction.py` | Tests whether friction holds equally well in every direction |
| `score.py`, `check_score.py` | Predicts the slide, measures it and judges the landing, and a test that the scoring notices faults, also in the whole job |
| `cell/` | The robot cell in the pictures, and a check that no parts cut into each other |

The cassette is a free body. It is never attached to the fork. The physics uses only simple boxes, and the detailed models are pictures that touch nothing.

## Run it

Set up one simulator, or both, with [INSTALL.md](INSTALL.md). They live in separate environments.

In Gazebo, every command starts with `pixi run`:

    pixi run python transfer.py gazebo trapezoid 0.8            # one transfer
    pixi run python transfer.py gazebo trapezoid 0.8 --mu 0.2   # with less friction
    pixi run python check.py gazebo                             # rerun the first table
    pixi run python view_gazebo.py trapezoid 0.8                # video of the full cell
    pixi run python check_friction.py gazebo                    # push a cassette in four directions (or square, the standard engine)
    pixi run python trip.py --gazebo --stop 2.5 --where corner  # the whole trip with an emergency stop in a corner (about 2 minutes)

In Genesis, with its environment active:

    python transfer.py genesis trapezoid 0.8           # one transfer
    python transfer.py arm trapezoid 0.8               # with the simulated arm
    python check.py genesis                            # rerun the first table (or arm, for the second one)
    python check_arm.py                                # test the arm model itself
    python check_score.py                              # test the scoring, no simulator needed
    python check_friction.py genesis                   # push a cassette in four directions
    python trials.py trapezoid 1.2                     # 300 random transfers (a few minutes)
    python job.py --accel 2.5 --other 2                # the whole job (about 2 minutes)
    python trip.py                                     # the whole trip (about 3 minutes)
    python trip.py --stop 2.5 --where corner           # the same with an emergency stop in a corner

Once a trip is recorded in both, `python both.py stop` puts them side by side. That needs Blender, or `--quick`. To see a saved Genesis run, use `python view_genesis.py runs/NAME.csv`.

## Limits

- The cassette's outside size and empty weight come from a published 200 mm cassette. Friction and all other values are my assumptions.
- Arm masses, torque limits and speed limits come from Universal Robots. How much it shakes is my assumption: 15 Hz when empty in one reference pose, 13.4 to 14.5 Hz along the carry, dying out slowly (damping 0.05). I also tried 8 Hz, 30 Hz and four times the damping on the 0.8 s move. The cassette missed the target every time, by 7 to 26 mm.
- The motors follow the plan perfectly, and only the gearboxes flex. Motor control errors and joint friction are not simulated. A run fails if any joint needs more torque or speed than it has. In the tables, that happened only in the trips where the arm stopped.
- The arm, lids and robot body cannot collide in the physics. A separate check of the planned path, about every 12 mm (30 mm while driving), found no drawn parts cutting into each other. It does not include sliding or shaking, and it could miss a brief touch between two checked positions.
- The robot drives on a flat floor and stays close to its planned path: within 0.4 mm in the good trip, and 0.9 mm in the fastest one. Wheels, suspension and floor joints are not simulated, so this says nothing about wheel grip or how hard the robot can really brake. The top speed matches [a real robot for 200 mm fabs](https://web.archive.org/web/2024/https://www.fabmatics.com/files/2023/04/mobile-robot-hero-fab-200-en-web.pdf). How hard it speeds up and brakes is my assumption.
- The trip starts with the boxes already on board. Taking a box off the rack and opening its latches are not simulated, and the lids move only in the pictures. So a lid cannot stop a cassette that tips.
- The shelf heights and the 900 mm loading height follow common 200 mm fab practice. The rack, the tool and the room are my own simple designs.
- The random trials and the job without driving run in Genesis only. Both simulators get the same machine, plan and motor model from me, so they check each other's physics, not my assumptions.
- The single transfers run on Gazebo's standard engine, whose friction is too strong along a diagonal. They move straight along one axis, where it is right.
- "Placed" means standing still and flat on the stand, less than 5 mm from the target and turned by less than 2 degrees. Those limits are mine.
- One friction value covers every contact in a run. Real rails, boxes and stands would each have their own.
- Nothing has been tested on real hardware.
