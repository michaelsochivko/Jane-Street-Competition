# The chip in this repository is P5 chip A1 (two lanes). The model's own default is the three-lane
# configuration "p5", so select the two-lane configuration here, as test/kairos_tb.py does.
import os

os.environ.setdefault("KAIROS_CONFIG", "p5two")
