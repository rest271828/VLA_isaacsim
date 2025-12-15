# demo_case2_dual_arm_coordination.py
# 案例2：双臂协调动作 + 相机数据读取
# 展示机器人双臂执行协调动作，并实时读取相机数据

from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})

import numpy as np
import cv2
from omni.isaac.core import World
from omni.isaac.core.robots import Robot
from omni.isaac.core.utils.stage import add_reference_to_stage, get_current_stage
from omni.isaac.core.utils.types import ArticulationAction
from omni.isaac.sensor import Camera
from pxr import UsdLux, Sdf

# ============================================================
# 配置
# ============================================================
USD_PATH = "/home/rest1/Pi_0/BRXURDF0401/BRXURDF0401/BRXURDF0401.usd"
ROBOT_PRIM_PATH = "/World/BRXURDF0401"

JOINT_NAMES_LEFT = [
    "ArmL02_Joint", "ArmL03_Joint", "ArmL04_Joint", 
    "ArmL05_Joint", "ArmL06_Joint", "ArmL07_Joint", "ArmL08_Joint"
]

JOINT_NAMES_RIGHT = [
    "ArmR02_Joint", "ArmR03_Joint", "ArmR04_Joint", 
    "ArmR05_Joint", "ArmR06_Joint", "ArmR07_Joint", "ArmR08_Joint"
]

class DualArmCoordinationDemo:
    """
    双臂协调动作演示类
    展示如何：
    1. 控制双臂执行协调动作（如双手合十、展开等）
    2. 实时读取相机数据
    3. 在相机视图中显示动作信息
    """
    
    def __init__(self):
        """初始化仿真环境和机器人"""
        self.world = World(stage_units_in_meters=1.0)
        self.setup_scene()
        
        print(f">>> 正在加载 USD 文件: {USD_PATH}")
        try:
            add_reference_to_stage(usd_path=USD_PATH, prim_path=ROBOT_PRIM_PATH)
        except Exception as e:
            print(f"!!! 加载失败: {e}")
            return
        
        self.robot = Robot(prim_path=ROBOT_PRIM_PATH, name="brx_robot")
        self.world.scene.add(self.robot)
        self.world.reset()
        
        self.find_joint_indices()
        self.setup_camera()
        print(">>> 初始化完成！")
    
    def setup_scene(self):
        """设置场景：添加地面和灯光"""
        self.world.scene.add_default_ground_plane()
        stage = get_current_stage()
        light_prim = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/defaultLight"))
        light_prim.CreateIntensityAttr(1500)
        light_prim.CreateAngleAttr(0.53)
    
    def find_joint_indices(self):
        """查找关节索引"""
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
        
        print(f">>> 左臂索引: {self.left_arm_indices}")
        print(f">>> 右臂索引: {self.right_arm_indices}")
    
    def find_head_link_path(self):
        """查找头部链接路径"""
        stage = get_current_stage()
        for prim in stage.Traverse():
            if "Head03_Link" in str(prim.GetPath()):
                return str(prim.GetPath())
        return None
    
    def setup_camera(self):
        """设置相机传感器"""
        head_path = self.find_head_link_path()
        if not head_path:
            print("!!! 警告: 找不到头部链接，无法安装相机")
            self.camera = None
            return
        
        camera_path = f"{head_path}/RobotCamera"
        self.camera = Camera(
            prim_path=camera_path,
            position=np.array([0.2, 0.0, 0.05]),
            frequency=30,
            resolution=(640, 480),
            orientation=np.array([1, 0, 0, 0])
        )
        self.camera.initialize()
        print(f">>> 相机已安装在: {camera_path}")
    
    def apply_coordination_action(self, step):
        """
        应用双臂协调动作
        动作模式：双手合十 -> 展开 -> 合十（循环）
        @param step: 当前仿真步数
        """
        # 计算动作周期（约4秒一个周期）
        cycle = (step * 0.05) % (2 * np.pi)
        
        # 左臂动作：从外向内
        left_shoulder = np.sin(cycle) * 0.6  # 肩部关节
        left_elbow = np.sin(cycle) * 0.8     # 肘部关节
        left_wrist = np.sin(cycle) * 0.4     # 腕部关节
        
        # 右臂动作：从外向内（镜像）
        right_shoulder = -np.sin(cycle) * 0.6
        right_elbow = -np.sin(cycle) * 0.8
        right_wrist = -np.sin(cycle) * 0.4
        
        # 获取当前所有关节位置
        full_pos = self.robot.get_joint_positions()
        
        # 应用左臂动作
        if len(self.left_arm_indices) >= 3:
            full_pos[self.left_arm_indices[0]] = left_shoulder  # 肩部
            full_pos[self.left_arm_indices[2]] = left_elbow     # 肘部
            full_pos[self.left_arm_indices[4]] = left_wrist     # 腕部
        
        # 应用右臂动作
        if len(self.right_arm_indices) >= 3:
            full_pos[self.right_arm_indices[0]] = right_shoulder
            full_pos[self.right_arm_indices[2]] = right_elbow
            full_pos[self.right_arm_indices[4]] = right_wrist
        
        # 应用动作
        action = ArticulationAction(joint_positions=full_pos)
        self.robot.apply_action(action)
    
    def read_camera_data(self):
        """读取相机数据"""
        if self.camera is None:
            return None
        
        try:
            rgba = self.camera.get_rgba()
            if rgba is None or rgba.size == 0:
                return None
            return rgba
        except Exception as e:
            print(f"!!! 读取相机数据失败: {e}")
            return None
    
    def display_camera_view(self, rgba, step):
        """显示相机视图，包含动作状态信息"""
        if rgba is None:
            return
        
        img_bgr = cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
        h, w, _ = img_bgr.shape
        
        # 计算当前动作阶段
        cycle = (step * 0.05) % (2 * np.pi)
        if cycle < np.pi:
            action_phase = "双手合十"
        else:
            action_phase = "双手展开"
        
        # 添加信息文本
        cv2.putText(img_bgr, f"Step: {step}", (10, 30), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.putText(img_bgr, f"动作: {action_phase}", (10, 60), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)
        
        # 添加十字准星
        cx, cy = w // 2, h // 2
        cv2.line(img_bgr, (cx - 20, cy), (cx + 20, cy), (0, 255, 0), 2)
        cv2.line(img_bgr, (cx, cy - 20), (cx, cy + 20), (0, 255, 0), 2)
        
        # 显示图像
        cv2.imshow("机器人相机视图 - 案例2：双臂协调", img_bgr)
        
        if cv2.waitKey(1) & 0xFF == ord('q'):
            return False
        return True
    
    def run(self):
        """运行主循环"""
        if not hasattr(self, 'robot'):
            print("!!! 机器人未正确加载，无法运行")
            return
        
        print(">>> 开始仿真循环... (按 'q' 键退出相机窗口)")
        print(">>> 动作模式：双手合十 <-> 展开")
        step = 0
        
        while simulation_app.is_running():
            self.world.step(render=True)
            
            if self.world.is_playing():
                # 应用协调动作
                self.apply_coordination_action(step)
                
                # 读取并显示相机数据
                if step % 5 == 0:  # 每5步读取一次
                    rgba = self.read_camera_data()
                    if rgba is not None:
                        if self.display_camera_view(rgba, step) is False:
                            break
                
                step += 1
        
        cv2.destroyAllWindows()
        simulation_app.close()
        print(">>> 仿真已关闭")

if __name__ == "__main__":
    demo = DualArmCoordinationDemo()
    demo.run()


