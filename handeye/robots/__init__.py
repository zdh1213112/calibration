"""Robot factories return context managers yielding a read_pose() callable."""

from .dobot import dobot
from .elite_cs66 import elite_cs66
from .franka import franka
from .jaka import jaka
from .xarm import xarm

ROBOTS = {
    "dobot": dobot,
    "elite-cs66": elite_cs66,
    "franka": franka,
    "jaka": jaka,
    "xarm": xarm,
}
