from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})


def main():
    from sim.scene import create_world, setup_scene
    from sim.robot import BRXRobot
    from sim.controller import WaveController, HoldController, IdleController
    from sim.config import CONTROL_MODE
    
    world = create_world()
    setup_scene(world)

    robot = BRXRobot(world)

    if CONTROL_MODE == "wave":
        controller = WaveController()
    elif CONTROL_MODE == "hold":
        controller = HoldController()
    else:
        controller = IdleController()

    step = 0
    while simulation_app.is_running():
        world.step(render=True)
        if world.is_playing():
            controller.step(robot, step)
            step += 1

    simulation_app.close()

if __name__ == "__main__":
    main()