# demo_case4_debug.py
# 案例4调试版本：简化版多相机，添加详细调试信息
# 用于诊断相机显示问题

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

class MultiCameraDebugDemo:
    """
    多相机调试版本
    添加详细的调试信息，帮助诊断相机问题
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
        light_prim.CreateIntensityAttr(2000)  # 增加光照强度
        light_prim.CreateAngleAttr(0.53)
        print(">>> 场景设置完成：地面和灯光已添加")
    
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
        """查找指定链接的路径，并打印所有找到的链接"""
        stage = get_current_stage()
        found_paths = []
        for prim in stage.Traverse():
            if link_name in str(prim.GetPath()):
                found_paths.append(str(prim.GetPath()))
        
        if found_paths:
            print(f">>> 找到链接 '{link_name}': {found_paths[0]}")
            return found_paths[0]
        else:
            print(f"!!! 未找到链接 '{link_name}'")
            # 打印所有包含 'Link' 的路径，帮助调试
            print(">>> 可用的链接路径（包含'Link'的）:")
            for prim in stage.Traverse():
                if "Link" in str(prim.GetPath()):
                    print(f"    - {prim.GetPath()}")
        return None
    
    def setup_cameras(self):
        """设置多个相机传感器，添加详细调试信息"""
        self.cameras = {}
        
        # 1. 头部相机（优先使用，通常最稳定）
        head_path = self.find_link_path("Head03_Link")
        if head_path:
            camera_path = f"{head_path}/HeadCamera"
            print(f">>> 正在创建头部相机: {camera_path}")
            try:
                self.cameras['head'] = Camera(
                    prim_path=camera_path,
                    position=np.array([0.3, 0.0, 0.1]),  # 更靠前，更高
                    frequency=30,
                    resolution=(640, 480),  # 使用更高分辨率，更容易看到内容
                    orientation=np.array([1, 0, 0, 0])
                )
                self.cameras['head'].initialize()
                print(f">>> ✓ 头部相机初始化成功")
            except Exception as e:
                print(f"!!! 头部相机初始化失败: {e}")
        
        # 2. 左腕相机（可选）
        left_wrist_path = self.find_link_path("ArmL08_Link")
        if left_wrist_path:
            camera_path = f"{left_wrist_path}/LeftWristCamera"
            print(f">>> 正在创建左腕相机: {camera_path}")
            try:
                self.cameras['left_wrist'] = Camera(
                    prim_path=camera_path,
                    position=np.array([0.15, 0.0, 0.0]),  # 更靠前
                    frequency=30,
                    resolution=(320, 240),
                    orientation=np.array([1, 0, 0, 0])
                )
                self.cameras['left_wrist'].initialize()
                print(f">>> ✓ 左腕相机初始化成功")
            except Exception as e:
                print(f"!!! 左腕相机初始化失败: {e}")
        
        # 3. 右腕相机（可选）
        right_wrist_path = self.find_link_path("ArmR08_Link")
        if right_wrist_path:
            camera_path = f"{right_wrist_path}/RightWristCamera"
            print(f">>> 正在创建右腕相机: {camera_path}")
            try:
                self.cameras['right_wrist'] = Camera(
                    prim_path=camera_path,
                    position=np.array([0.15, 0.0, 0.0]),  # 更靠前
                    frequency=30,
                    resolution=(320, 240),
                    orientation=np.array([1, 0, 0, 0])
                )
                self.cameras['right_wrist'].initialize()
                print(f">>> ✓ 右腕相机初始化成功")
            except Exception as e:
                print(f"!!! 右腕相机初始化失败: {e}")
        
        print(f">>> 总共成功安装 {len(self.cameras)} 个相机")
        if len(self.cameras) == 0:
            print("!!! 错误: 没有成功安装任何相机！")
    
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
        """读取所有相机的数据，添加详细调试信息"""
        images = {}
        for name, camera in self.cameras.items():
            try:
                rgba = camera.get_rgba()
                if rgba is None:
                    continue
                
                if rgba.size == 0:
                    continue
                
                # 检查图像统计信息
                min_val = np.min(rgba)
                max_val = np.max(rgba)
                mean_val = np.mean(rgba)
                
                # 如果图像不是全黑（至少有一些非零像素）
                if max_val > 0:
                    images[name] = rgba
                    # 只在第一次成功读取时打印
                    if not hasattr(self, '_camera_read_success'):
                        self._camera_read_success = set()
                    if name not in self._camera_read_success:
                        print(f">>> ✓ 相机 '{name}' 成功读取数据: shape={rgba.shape}, "
                              f"min={min_val:.1f}, max={max_val:.1f}, mean={mean_val:.1f}")
                        self._camera_read_success.add(name)
                else:
                    # 只在第一次检测到全黑时打印
                    if not hasattr(self, '_camera_black_warned'):
                        self._camera_black_warned = set()
                    if name not in self._camera_black_warned:
                        print(f"!!! 警告: 相机 '{name}' 返回全黑图像（可能位置不对或需要等待）")
                        self._camera_black_warned.add(name)
                        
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
            cv2.putText(img, "Head Camera", (10, 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(img, f"Step: {step}", (10, 60), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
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
        
        # 垂直拼接所有行
        if len(rows) > 0:
            combined = np.vstack(rows)
            cv2.imshow("多相机视图 - 调试版", combined)
            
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
        print(">>> 提示: 相机需要一些时间初始化，请等待20-30帧...")
        step = 0
        
        while simulation_app.is_running():
            self.world.step(render=True)
            
            if self.world.is_playing():
                # 应用动作
                self.apply_simple_action(step)
                
                # 等待相机初始化完成（至少30帧）
                if step >= 30:
                    # 读取并显示所有相机数据
                    if step % 5 == 0:  # 每5步读取一次
                        images = self.read_all_cameras()
                        if len(images) > 0:
                            if self.display_multi_camera_view(images, step) is False:
                                break
                        elif step % 100 == 0:  # 每100步打印一次调试信息
                            print(f">>> 调试: Step {step}, 未读取到任何相机数据")
                            print(f">>> 调试: 已安装的相机: {list(self.cameras.keys())}")
                
                step += 1
        
        cv2.destroyAllWindows()
        simulation_app.close()
        print(">>> 仿真已关闭")

if __name__ == "__main__":
    demo = MultiCameraDebugDemo()
    demo.run()

