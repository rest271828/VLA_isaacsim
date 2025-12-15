# demo_case1_basic_wave.py
# 案例1：基础挥手动作 + 相机数据读取
# 模仿 sim_test.py 的结构，展示机器人执行简单动作并读取相机数据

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

# 关节定义
JOINT_NAMES_LEFT = [
    "ArmL02_Joint", "ArmL03_Joint", "ArmL04_Joint", 
    "ArmL05_Joint", "ArmL06_Joint", "ArmL07_Joint", "ArmL08_Joint"
]

JOINT_NAMES_RIGHT = [
    "ArmR02_Joint", "ArmR03_Joint", "ArmR04_Joint", 
    "ArmR05_Joint", "ArmR06_Joint", "ArmR07_Joint", "ArmR08_Joint"
]

class BasicWaveDemo:
    """
    基础挥手演示类
    展示如何：
    1. 启动仿真环境
    2. 加载机器人模型
    3. 设置相机传感器
    4. 执行简单的挥手动作
    5. 读取并显示相机数据
    """
    
    def __init__(self):
        """初始化仿真环境和机器人"""
        self.world = World(stage_units_in_meters=1.0)
        
        # 设置场景（添加地面和灯光）
        self.setup_scene()
        
        # 加载机器人模型
        print(f">>> 正在加载 USD 文件: {USD_PATH}")
        try:
            add_reference_to_stage(usd_path=USD_PATH, prim_path=ROBOT_PRIM_PATH)
        except Exception as e:
            print(f"!!! 加载失败: {e}")
            return
        
        self.robot = Robot(prim_path=ROBOT_PRIM_PATH, name="brx_robot")
        self.world.scene.add(self.robot)
        self.world.reset()
        
        # 查找关节索引
        print(">>> 正在查找关节索引...")
        self.find_joint_indices()
        
        # 设置相机
        print(">>> 正在设置相机...")
        self.setup_camera()
        
        print(">>> 初始化完成！")
    
    def setup_scene(self):
        """设置场景：添加地面和灯光"""
        # 添加默认地面
        self.world.scene.add_default_ground_plane()
        
        # 添加平行光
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
        """查找头部链接路径，用于安装相机"""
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
            position=np.array([0.2, 0.0, 0.05]),  # 相机位置（相对于头部）
            frequency=30,  # 帧率
            resolution=(640, 480),  # 分辨率
            orientation=np.array([1, 0, 0, 0])  # 四元数朝向
        )
        self.camera.initialize()
        print(f">>> 相机已安装在: {camera_path}")
    
    def apply_wave_action(self, step):
        """
        应用挥手动作
        @param step: 当前仿真步数
        """
        # 使用正弦波生成平滑的挥手动作
        wave_left = np.sin(step * 0.05) * 0.5  # 左臂
        wave_right = np.sin(step * 0.05 + np.pi) * 0.5  # 右臂（相位相反）
        
        # 获取当前所有关节位置
        full_pos = self.robot.get_joint_positions()
        
        # 控制左臂第二个关节（ArmL03_Joint）
        if len(self.left_arm_indices) > 1:
            idx = self.left_arm_indices[1]
            full_pos[idx] = wave_left
        
        # 控制右臂第二个关节（ArmR03_Joint）
        if len(self.right_arm_indices) > 1:
            idx = self.right_arm_indices[1]
            full_pos[idx] = wave_right
        
        # 应用动作
        action = ArticulationAction(joint_positions=full_pos)
        self.robot.apply_action(action)
    
    def read_camera_data(self):
        """
        读取相机数据
        @return: 相机图像（RGBA格式），如果失败返回None
        """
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
        """
        显示相机视图
        @param rgba: RGBA格式的图像
        @param step: 当前仿真步数
        """
        if rgba is None:
            return
        
        # 转换为BGR格式（OpenCV使用）
        img_bgr = cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
        
        # 添加信息文本
        h, w, _ = img_bgr.shape
        cv2.putText(img_bgr, f"Step: {step}", (10, 30), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        
        # 添加十字准星
        cx, cy = w // 2, h // 2
        cv2.line(img_bgr, (cx - 20, cy), (cx + 20, cy), (0, 255, 0), 2)
        cv2.line(img_bgr, (cx, cy - 20), (cx, cy + 20), (0, 255, 0), 2)
        
        # 显示图像
        cv2.imshow("机器人相机视图 - 案例1：基础挥手", img_bgr)
        
        # 按 'q' 键退出
        if cv2.waitKey(1) & 0xFF == ord('q'):
            return False
        return True
    
    def run(self):
        """运行主循环"""
        if not hasattr(self, 'robot'):
            print("!!! 机器人未正确加载，无法运行")
            return
        
        print(">>> 开始仿真循环... (按 'q' 键退出相机窗口)")
        step = 0
        
        while simulation_app.is_running():
            self.world.step(render=True)
            
            if self.world.is_playing():
                # 应用挥手动作
                self.apply_wave_action(step)
                
                # 读取相机数据（每10步读取一次，避免过于频繁）
                if step % 10 == 0:
                    rgba = self.read_camera_data()
                    if rgba is not None:
                        if self.display_camera_view(rgba, step) is False:
                            break
                
                step += 1
        
        cv2.destroyAllWindows()
        simulation_app.close()
        print(">>> 仿真已关闭")

if __name__ == "__main__":
    demo = BasicWaveDemo()
    demo.run()


