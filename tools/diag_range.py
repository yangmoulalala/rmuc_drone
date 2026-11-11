import sys

sys.path.insert(0, "/home/yang/drone")

from tools.diag import diag
import tools.costcheck as cc

for dmin, dmax, horizon in ((1.5, 3.0, 150), (3.0, 6.0, 220),
                            (6.0, 11.0, 300), (11.0, 15.0, 400)):
    diag(n=256, dmax=dmax, dmin=dmin, horizon=horizon, tag="BASELINE")
