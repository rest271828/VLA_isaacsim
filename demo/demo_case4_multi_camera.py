# demo_case4_multi_camera.py
# 案例4：多相机视角 + 简单动作
# 展示如何设置多个相机（头部、左腕、右腕），并同时读取多个视角的数据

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

class MultiCameraDemo:
    """
    多相机演示类
    展示如何：
    1. 在机器人不同部位安装多个相机
    2. 同时读取多个视角的数据
    3. 在窗口中并排显示多个相机视图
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
        self.setup_cameras()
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
    
    def find_link_path(self, link_name):
        """查找指定链接的路径"""
        stage = get_current_stage()
        for prim in stage.Traverse():
            if link_name in str(prim.GetPath()):
                return str(prim.GetPath())
        return None
    
    def setup_cameras(self):
        """设置多个相机传感器"""
        self.cameras = {}
        
        # 1. 头部相机
        head_path = self.find_link_path("Head03_Link")
        if head_path:
            camera_path = f"{head_path}/HeadCamera"
            self.cameras['head'] = Camera(
                prim_path=camera_path,
                position=np.array([0.2, 0.0, 0.05]),  # 相机稍微向前，避免埋在模型里
                frequency=30,
                resolution=(320, 240),
                orientation=np.array([1, 0, 0, 0])  # 默认朝向
            )
            self.cameras['head'].initialize()
            print(f">>> 头部相机已安装: {camera_path}")
        
        # 2. 左腕相机（尝试找到左臂末端链接）
        left_wrist_path = self.find_link_path("ArmL08_Link")
        if left_wrist_path:
            camera_path = f"{left_wrist_path}/LeftWristCamera"
            self.cameras['left_wrist'] = Camera(
                prim_path=camera_path,
                position=np.array([0.1, 0.0, 0.0]),  # 稍微向前，避免埋在手腕里
                frequency=30,
                resolution=(320, 240),
                orientation=np.array([1, 0, 0, 0])
            )
            self.cameras['left_wrist'].initialize()
            print(f">>> 左腕相机已安装: {camera_path}")
        
        # 3. 右腕相机
        right_wrist_path = self.find_link_path("ArmR08_Link")
        if right_wrist_path:
            camera_path = f"{right_wrist_path}/RightWristCamera"
            self.cameras['right_wrist'] = Camera(
                prim_path=camera_path,
                position=np.array([0.1, 0.0, 0.0]),  # 稍微向前，避免埋在手腕里
                frequency=30,
                resolution=(320, 240),
                orientation=np.array([1, 0, 0, 0])
            )
            self.cameras['right_wrist'].initialize()
            print(f">>> 右腕相机已安装: {camera_path}")
        
        if len(self.cameras) == 0:
            print("!!! 警告: 没有成功安装任何相机")
    
    def apply_simple_action(self, step):
        """应用简单的手臂动作"""
        wave = np.sin(step * 0.05) * 0.5
        
        full_pos = self.robot.get_joint_positions()
        
        if len(self.left_arm_indices) > 1:
            full_pos[self.left_arm_indices[1]] = wave
        
        if len(self.right_arm_indices) > 1:
            full_pos[self.right_arm_indices[1]] = -wave
        
        action = ArticulationAction(joint_positions=full_pos)
        self.robot.apply_action(action)
    
    def read_all_cameras(self):
        """读取所有相机的数据"""
        images = {}
        for name, camera in self.cameras.items():
            try:
                rgba = camera.get_rgba()
                # 检查数据有效性：确保不是全黑图像
                if rgba is not None and rgba.size > 0:
                    # 检查图像是否有效（不是全零）
                    if np.any(rgba > 0):  # 至少有一些非零像素
                        images[name] = rgba
                    # else:
                    #     print(f"!!! 警告: 相机 {name} 返回全黑图像")
            except Exception as e:
                print(f"!!! 读取相机 {name} 失败: {e}")
        return images
    
    def display_multi_camera_view(self, images, step):
        """并排显示多个相机视图"""
        if len(images) == 0:
            return
        
        # 转换为BGR格式
        bgr_images = {}
        for name, rgba in images.items():
            bgr_images[name] = cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
        
        # 创建并排视图
        rows = []
        max_width = 0
        
        # 第一行：头部相机（如果存在）
        if 'head' in bgr_images:
            img = bgr_images['head'].copy()
            cv2.putText(img, "Head Camera", (10, 20), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            rows.append(img)
            max_width = max(max_width, img.shape[1])
        
        # 第二行：左右腕相机
        wrist_row = []
        if 'left_wrist' in bgr_images:
            img = bgr_images['left_wrist'].copy()
            cv2.putText(img, "Left Wrist", (10, 20), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            wrist_row.append(img)
            max_width = max(max_width, img.shape[1])
        
        if 'right_wrist' in bgr_images:
            img = bgr_images['right_wrist'].copy()
            cv2.putText(img, "Right Wrist", (10, 20), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            wrist_row.append(img)
            max_width = max(max_width, img.shape[1])
        
        # 统一宽度并拼接
        if len(rows) > 0:
            rows[0] = cv2.resize(rows[0], (max_width, rows[0].shape[0]))
        
        if len(wrist_row) > 0:
            for i, img in enumerate(wrist_row):
                wrist_row[i] = cv2.resize(img, (max_width // len(wrist_row), img.shape[0]))
            if len(wrist_row) == 2:
                wrist_combined = np.hstack(wrist_row)
            else:
                wrist_combined = wrist_row[0]
            rows.append(wrist_combined)
        
        # 添加步数信息
        if len(rows) > 0:
            cv2.putText(rows[0], f"Step: {step}", (10, rows[0].shape[0] - 10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        
        # 垂直拼接所有行
        if len(rows) > 0:
            combined = np.vstack(rows)
            cv2.imshow("多相机视图 - 案例4", combined)
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                return False
        return True
    
    def run(self):
        """运行主循环"""
        if not hasattr(self, 'robot'):
            print("!!! 机器人未正确加载，无法运行")
            return
        
        print(">>> 开始仿真循环... (按 'q' 键退出相机窗口)")
        print(f">>> 已安装 {len(self.cameras)} 个相机")
        print(">>> 提示: 相机需要几帧时间初始化，请稍候...")
        step = 0
        
        while simulation_app.is_running():
            self.world.step(render=True)
            
            if self.world.is_playing():
                # 应用动作
                self.apply_simple_action(step)
                
                # 等待相机初始化完成（至少20帧）
                if step >= 20:
                    # 读取并显示所有相机数据
                    if step % 5 == 0:  # 每5步读取一次，提高更新频率
                        images = self.read_all_cameras()
                        if len(images) > 0:
                            if self.display_multi_camera_view(images, step) is False:
                                break
                        elif step % 50 == 0:  # 每50步打印一次调试信息
                            print(f">>> 调试: Step {step}, 未读取到任何相机数据")
                
                step += 1
        
        cv2.destroyAllWindows()
        simulation_app.close()
        print(">>> 仿真已关闭")

if __name__ == "__main__":
    demo = MultiCameraDemo()
    demo.run()

