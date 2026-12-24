#!/usr/bin/env python3
"""Run the authors' osmAGPathPlanning.py after defining the global that map_drawer.py lacks."""
import os
import runpy
import sys

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts")
sys.path.insert(0, SCRIPTS)

import map_drawer  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

map_drawer.ax = plt.figure().add_subplot()  # NameError "ax" in the released code
runpy.run_path(os.path.join(SCRIPTS, "osmAGPathPlanning.py"), run_name="__main__")
