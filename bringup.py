from isaacsim import SimulationApp

# 启动配置：headless=False 表示我们需要图形界面
config = {"headless": False}
simulation_app = SimulationApp(config)

# --- 这一步很重要 ---
# 只有等 SimulationApp 启动后，才能导入 omni 相关的库
import omni.kit.commands
from omni.isaac.core.utils.extensions import enable_extension

# 确保 URDF 导入插件被启用 (为了保险起见)
enable_extension("omni.importer.urdf")

print("Isaac Sim GUI is running... Press Ctrl+C in terminal to close.")

# 保持窗口运行的死循环
while simulation_app.is_running():
    simulation_app.update()

simulation_app.close()