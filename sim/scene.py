from omni.isaac.core import World
from omni.isaac.core.utils.stage import add_reference_to_stage
from sim.config import USD_PATH, ROBOT_PRIM_PATH

def create_world():
    world = World(stage_units_in_meters=1.0)
    return world

def load_robot():
    add_reference_to_stage(
        usd_path=USD_PATH, 
        prim_path=ROBOT_PRIM_PATH
    )

def setup_scene(world):
    load_robot()
    world.reset()