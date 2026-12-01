"""Make the two packages and the simulator importable.

The packages are found through NEXUS_PKG_DIR (the folder that holds linak_steering/ and
ps4_teleop/). Default: the repository root (the folder above tests/).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.environ.get("NEXUS_PKG_DIR", os.path.join(HERE, "..", ".."))      # repository root
for path in (os.path.join(PKG_DIR, "linak_steering"), os.path.join(PKG_DIR, "ps4_teleop"),
             os.path.join(HERE, "..")):
    sys.path.insert(0, os.path.abspath(path))
