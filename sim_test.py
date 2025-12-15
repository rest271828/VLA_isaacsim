# sim_client.py
# 修复版：适配 Pip 安装环境 (Isaac Sim 4.x)

# ---------------------------------------------------------
# 1. 启动仿真器 (Pip 版必须最先执行这一步)
# ---------------------------------------------------------
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False}) 

# ---------------------------------------------------------
# 2. 现在可以安全地导入 omni 模块了
# ---------------------------------------------------------
import numpy as np
# import zmq 
from omni.isaac.core import World
from omni.isaac.core.robots import Robot
from omni.isaac.core.utils.stage import add_reference_to_stage
from omni.isaac.core.utils.types import ArticulationAction

# ---------------------------------------------------------
# 3. 关键配置
# ---------------------------------------------------------
# 您的 USD 文件绝对路径
USD_PATH = "/home/rest1/Pi_0/BRXURDF0401/BRXURDF0401/BRXURDF0401.usd"

# 机器人根节点路径
ROBOT_PRIM_PATH = "/World/BRXURDF0401"

# ---------------------------------------------------------
# 4. 关节定义
# ---------------------------------------------------------
JOINT_NAMES_LEFT = [
    "ArmL02_Joint", "ArmL03_Joint", "ArmL04_Joint", 
    "ArmL05_Joint", "ArmL06_Joint", "ArmL07_Joint", "ArmL08_Joint"
]

JOINT_NAMES_RIGHT = [
    "ArmR02_Joint", "ArmR03_Joint", "ArmR04_Joint", 
    "ArmR05_Joint", "ArmR06_Joint", "ArmR07_Joint", "ArmR08_Joint"
]

GRIPPER_LEFT_JOINTS = ["JawBlock03_Joint", "JawBlock04_Joint"]
GRIPPER_RIGHT_JOINTS = ["JawBlock01_Joint", "JawBlock02_Joint"]

class BRXRobotClient:
    def __init__(self):
        self.world = World(stage_units_in_meters=1.0)
        
        print(f">>> 正在加载 USD 文件: {USD_PATH}")
        try:
            add_reference_to_stage(usd_path=USD_PATH, prim_path=ROBOT_PRIM_PATH)
        except Exception as e:
            print(f"!!! 加载失败: {e}")
            return

        self.robot = Robot(prim_path=ROBOT_PRIM_PATH, name="brx_robot")
        self.world.scene.add(self.robot)
        
        self.world.reset()
        print(">>> 机器人已加载，正在查找关节索引...")
        self.find_joint_indices()

    def find_joint_indices(self):
        all_dof_names = self.robot.dof_names
        def get_indices(target_names):
            indices = []
            for name in target_names:
                if name in all_dof_names:
                    indices.append(all_dof_names.index(name))
                else:
                    print(f"!!! 警告: 找不到关节 {name}")
            return indices

        self.left_arm_indices = get_indices(JOINT_NAMES_LEFT)
        self.right_arm_indices = get_indices(JOINT_NAMES_RIGHT)
        self.left_gripper_indices = get_indices(GRIPPER_LEFT_JOINTS)
        self.right_gripper_indices = get_indices(GRIPPER_RIGHT_JOINTS)
        
        print(f">>> 索引映射完成。左臂索引: {self.left_arm_indices}")

    def apply_test_action(self, step):
        """测试模式：挥手动作"""
        wave = np.sin(step * 0.05) * 0.5
        full_pos = self.robot.get_joint_positions()
        
        if len(self.left_arm_indices) > 1:
            idx = self.left_arm_indices[1]
            full_pos[idx] = wave

        if len(self.right_arm_indices) > 1:
            idx = self.right_arm_indices[1]
            full_pos[idx] = -wave
            
        action = ArticulationAction(joint_positions=full_pos)
        self.robot.apply_action(action)

    def run(self):
        if not hasattr(self, 'robot'): return
        print(">>> 开始仿真循环... (按 Ctrl+C 停止)")
        step = 0
        while simulation_app.is_running():
            self.world.step(render=True)
            if self.world.is_playing():
                self.apply_test_action(step)
                step += 1
        simulation_app.close()

if __name__ == "__main__":
    client = BRXRobotClient()
    client.run()