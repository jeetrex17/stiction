"""Where things stand in the robot cell. Metres.
robot.py and job.py use ROBOT, START, FLANGE and the box sizes. The rest is for pictures only.

World frame = design.py frame: x sideways, y along the fork, z up,
origin at the centre of the cassette base on the pickup stand.
"""
FLOOR = -0.900                       # same as design.py
ROBOT = (0.70, 0.15, 0.43)           # where the arm bolts on: top of the centre post of the parked robot
START = [-1.73, -2.40, -1.63, -2.26, 1.41, 3.14]     # joint angles to start solving from: elbow up
FLANGE = (0.0, -0.255, 0.175)        # the arm's flange, measured from the fork
RACK = (5.40, 0.15, 180)             # where the robot parks at the storage rack, in the next bay: x, y, and turn in degrees
LANE = 1.10                          # x of the line it drives along in the tool's bay
AISLE = -3.40                        # y of the line it drives along in the main aisle, which joins the bays

# Mobile robot: base, housing, turntable and pedestal  (heights above the floor)
BASE = (0.75, 0.70, 0.385)           # width, length, height
BASE_LIFT = 0.025
HOUSING = (0.79, 0.74, 0.520)
HOUSING_Z = 0.410                    # underside of the housing
TABLE_Z = 0.960                      # top face of the turntable
TABLE_T = 0.010
PEDESTAL_R = 0.054
FLANGE_Z = 1.330                     # where the arm bolts on
HOLDER = 0.009                       # floor thickness of a lot-box holder

# Four lot boxes in a pinwheel. The first one faces the transfer line.
BOX_OUT, BOX_SIDE = 0.300, 0.060     # radial and sideways offset of each box centre

# Lot box: width x, length y at the bottom, at the seam and at the top of the lid
BOX_BOTTOM = (0.236, 0.236)
BOX_SEAM = (0.286, 0.268)
BOX_TOP = (0.248, 0.226)
BOX_H = 0.285
BOX_FLOOR = 0.008                    # cassette base above the box underside
# Height of the stepped seam along y: low at the latches (-y), high at the hinges (+y)
SEAM = [(-0.2, .072), (-.078, .072), (-.052, .120), (.058, .120), (.092, .192), (0.2, .192)]
HINGE = (0.140, 0.196)               # y, z of the lid hinge line
LID_OPEN = 90                        # degrees


def seam(y):
    for (y0, z0), (y1, z1) in zip(SEAM, SEAM[1:]):
        if y <= y1:
            return z0 + (z1 - z0) * (y - y0) / (y1 - y0)
    return SEAM[-1][1]
