"""Robot factories return context managers yielding a read_pose() callable."""

from .dobot import dobot
from .franka import franka
from .jaka import jaka
from .xarm import xarm

ROBOTS = {"dobot": dobot, "franka": franka, "jaka": jaka, "xarm": xarm}
