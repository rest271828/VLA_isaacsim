# sim_live_view.py (修复版：添加光照和地面)
# ---------------------------------------------------------
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False}) 

import numpy as np
import cv2
from omni.isaac.core import World
from omni.isaac.core.robots import Robot
from omni.isaac.core.utils.stage import add_reference_to_stage, get_current_stage
from omni.isaac.core.utils.types import ArticulationAction
from omni.isaac.sensor import Camera

# [新增] 引入用于创建灯光的库
from pxr import UsdLux, Sdf 

# ---------------------------------------------------------
# 配置路径
# ---------------------------------------------------------
USD_PATH = "/home/rest1/Pi_0/BRXURDF0401/BRXURDF0401/BRXURDF0401.usd"
ROBOT_PRIM_PATH = "/World/BRXURDF0401"
JOINT_NAMES_RIGHT = ["ArmR02_Joint", "ArmR03_Joint", "ArmR04_Joint", "ArmR05_Joint", "ArmR06_Joint", "ArmR07_Joint", "ArmR08_Joint"]

class BRXLiveBot:
    def __init__(self):
        self.world = World(stage_units_in_meters=1.0)
        
        # -------------------------------------------------
        # [核心修复] 1. 先把环境搭建好：加光、加地
        # -------------------------------------------------
        self.setup_scene()

        # 2. 加载机器人
        print(f">>> [Loader] Loading USD...")
        add_reference_to_stage(usd_path=USD_PATH, prim_path=ROBOT_PRIM_PATH)
        self.robot = Robot(prim_path=ROBOT_PRIM_PATH, name="brx_robot")
        self.world.scene.add(self.robot)
        
        self.world.reset()
        self.find_joint_indices()
        
        # 3. 配置相机
        self.setup_camera()
        print(">>> [System] Camera initialized. Scene lit.")

    def setup_scene(self):
        """[新增函数] 创建地面和灯光"""
        # 1. 添加默认地面
        self.world.scene.add_default_ground_plane()
        
        # 2. 添加一个类似于太阳的平行光 (Distant Light)
        stage = get_current_stage()
        # 在 USD 路径 /World/defaultLight 创建灯光
        light_prim = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/defaultLight"))
        # 设置强度 (Intensity)，如果不亮可以调大这个数值 (比如 3000, 5000)
        light_prim.CreateIntensityAttr(1500) 
        # 设置角度 (让阴影柔和一点)
        light_prim.CreateAngleAttr(0.53)
        # 稍微旋转一下光照角度，避免正面平光 (Z轴旋转)
        xform = UsdGeom.Xformable(light_prim) if hasattr(UsdLux, "Xformable") else None 
        # 注意：简单起见，默认朝向通常也能照亮。如果还是黑，我们稍后调角度。

    def find_joint_indices(self):
        all_dof_names = self.robot.dof_names
        self.right_arm_indices = [all_dof_names.index(n) for n in JOINT_NAMES_RIGHT if n in all_dof_names]

    def find_head_link_path(self):
        stage = get_current_stage()
        for prim in stage.Traverse():
            if "Head03_Link" in str(prim.GetPath()):
                return str(prim.GetPath())
        return None

    def setup_camera(self):
        head_path = self.find_head_link_path()
        if not head_path:
            return

        camera_path = f"{head_path}/RobotCamera"
        self.camera = Camera(
            prim_path=camera_path,
            # [调整] 把相机稍微再往外拉一点 (x=0.2)，防止埋在模型里
            position=np.array([0.2, 0.0, 0.05]), 
            frequency=30,
            resolution=(640, 480),
            # 相机朝向：Isaac Sim 相机默认沿 -Z 看。
            # 如果画面不对，可能需要调整 orientation (四元数 w, x, y, z)
            orientation=np.array([1, 0, 0, 0])
        )
        self.camera.initialize()

    def wave_hands(self, step):
        wave = np.sin(step * 0.1) * 0.8
        full_pos = self.robot.get_joint_positions()
        if len(self.right_arm_indices) > 3:
            full_pos[self.right_arm_indices[0]] = -0.5 
            full_pos[self.right_arm_indices[3]] = wave + 0.5
        action = ArticulationAction(joint_positions=full_pos)
        self.robot.apply_action(action)

    def process_and_show_frame(self, step):
        if step < 20: return
        if not self.camera: return

        rgba = self.camera.get_rgba()
        if rgba is None or rgba.size == 0: return

        img_bgr = cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
        
        # 画十字准星
        h, w, _ = img_bgr.shape
        cx, cy = w // 2, h // 2
        cv2.line(img_bgr, (cx - 20, cy), (cx + 20, cy), (0, 255, 0), 2)
        cv2.line(img_bgr, (cx, cy - 20), (cx, cy + 20), (0, 255, 0), 2)
        cv2.putText(img_bgr, f"Step: {step}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        cv2.imshow("Robot Camera View", img_bgr)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            return False
        return True

    def run(self):
        print(">>> Simulation Started...")
        step = 0
        while simulation_app.is_running():
            self.world.step(render=True)
            if self.world.is_playing():
                self.wave_hands(step)
                if self.process_and_show_frame(step) is False: break
                step += 1
        cv2.destroyAllWindows()
        simulation_app.close()

if __name__ == "__main__":
    bot = BRXLiveBot()
    bot.run()