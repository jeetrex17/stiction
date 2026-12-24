"""Where things stand in the robot cell. Metres. Pictures only: nothing here affects the physics.

World frame = design.py frame: x sideways, y along the fork, z up,
origin at the centre of the cassette base on the pickup stand.
"""
FLOOR = -0.900                       # same as design.py
ROBOT = (0.70, 0.25, 0.10)           # where the arm bolts on, on top of its pedestal
START = [-2.08, -2.82, -0.66, -2.80, 1.06, 3.14]     # joint angles to start solving from: elbow up
FLANGE = (0.0, -0.255, 0.175)        # the arm's flange, measured from the fork
