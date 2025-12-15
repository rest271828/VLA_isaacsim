# sim_client_ws.py
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})

import asyncio
import websockets
import json
import base64
import numpy as np
import cv2  # 需要 pip install opencv-python 用于图像编码
from omni.isaac.core import World
from omni.isaac.core.robots import Robot
from omni.isaac.core.utils.stage import add_reference_to_stage
from omni.isaac.core.utils.types import ArticulationAction

# === 配置 ===
USD_PATH = "/home/rest1/Pi_0/BRXURDF0401/BRXURDF0401/BRXURDF0401.usd"
ROBOT_PRIM_PATH = "/World/BRXURDF0401"
WS_URL = "ws://localhost:8765"

# === 关节定义 (16维) ===
# 必须与服务器的输出顺序严格一致！
JOINT_ORDER = [
    # 左臂 (7)
    "ArmL02_Joint", "ArmL03_Joint", "ArmL04_Joint", "ArmL05_Joint", "ArmL06_Joint", "ArmL07_Joint", "ArmL08_Joint",
    # 左爪 (1) - 注意：OpenPi通常输出一个标量控制夹爪
    "JawBlock03_Joint", 
    # 右臂 (7)
    "ArmR02_Joint", "ArmR03_Joint", "ArmR04_Joint", "ArmR05_Joint", "ArmR06_Joint", "ArmR07_Joint", "ArmR08_Joint",
    # 右爪 (1)
    "JawBlock01_Joint"
]

class BRXWebSocketClient:
    def __init__(self):
        self.world = World(stage_units_in_meters=1.0)
        add_reference_to_stage(usd_path=USD_PATH, prim_path=ROBOT_PRIM_PATH)
        self.robot = Robot(prim_path=ROBOT_PRIM_PATH, name="brx_robot")
        self.world.scene.add(self.robot)
        self.world.reset()
        
        # 查找关节索引
        self.joint_indices = []
        for name in JOINT_ORDER:
            idx = self.robot.dof_names.index(name)
            self.joint_indices.append(idx)
            
        print(f">>> 关节索引映射完成，控制维度: {len(self.joint_indices)}")

    def get_observation(self):
        """获取图像并转为 Base64 (模拟 Aloha 格式)"""
        # 这里暂时用全黑图像代替真实相机获取
        # 真实代码应使用 self.camera.get_rgba()
        dummy_img = np.zeros((224, 224, 3), dtype=np.uint8)
        
        # 编码为 JPEG
        _, buffer = cv2.imencode('.jpg', dummy_img)
        img_str = base64.b64encode(buffer).decode('utf-8')
        
        # 构建 Input of Pi*0.pdf 要求的字典 [cite: 48, 52]
        return {
            "prompt": "move arms",
            "state": self.robot.get_joint_positions().tolist(),
            "images": {
                "cam_high": img_str,
                "cam_low": img_str,          # 暂时复用
                "cam_left_wrist": img_str,
                "cam_right_wrist": img_str
            }
        }

    async def run_loop(self):
        print(f">>> 正在连接 WebSocket: {WS_URL} ...")
        async with websockets.connect(WS_URL) as ws:
            print(">>> 连接成功！开始仿真循环...")
            
            while simulation_app.is_running():
                self.world.step(render=True)
                if not self.world.is_playing():
                    continue
                
                # 1. 获取输入
                obs = self.get_observation()
                
                # 2. 发送请求
                await ws.send(json.dumps(obs))
                
                # 3. 接收 Action Chunk (50 steps)
                response = await ws.recv()
                result = json.loads(response)
                actions = result["actions"] # [cite: 325]
                
                # 4. 执行这 50 步 (Chunk Execution)
                # 这是一个关键的 Sim-to-Real 策略：接收一次，执行一串
                for action_vec in actions:
                    # 将 16维 action_vec 映射到机器人关节
                    # 注意：如果模型输出是归一化的(-1,1)，这里需要反归一化
                    # 假设 Mock Server 输出的是真实弧度
                    
                    full_pos = self.robot.get_joint_positions()
                    for i, target_val in enumerate(action_vec):
                        if i < len(self.joint_indices):
                            full_pos[self.joint_indices[i]] = target_val
                            
                    self.robot.apply_action(ArticulationAction(joint_positions=full_pos))
                    
                    # 重要：执行每一微步都要 step 物理引擎
                    self.world.step(render=True)

if __name__ == "__main__":
    client = BRXWebSocketClient()
    # 在 Isaac Sim 的 Python 环境中运行 asyncio loop
    asyncio.run(client.run_loop())
    simulation_app.close()