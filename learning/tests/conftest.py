# Lets the tests import the learning scripts, which are plain files and not an installed package

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
