# Isaac Sim 仿真环境案例说明

本目录包含了4个不同的案例，帮助您熟悉 Isaac Sim 仿真环境。每个案例都展示了如何启动仿真、让机器人执行动作，以及读取相机数据。

## 案例列表

### 案例1：基础挥手动作 (`demo_case1_basic_wave.py`)

**功能**：
- 机器人双臂执行简单的挥手动作
- 在头部安装单个相机
- 实时读取并显示相机数据

**特点**：
- 最简单的入门案例
- 使用正弦波生成平滑的挥手动作
- 左臂和右臂相位相反，形成对称动作

**运行方式**：
```bash
python demo_case1_basic_wave.py
```

**关键代码片段**：
- 相机设置：在 `Head03_Link` 上安装相机
- 动作控制：控制 `ArmL03_Joint` 和 `ArmR03_Joint`
- 数据读取：每10步读取一次相机数据

---

### 案例2：双臂协调动作 (`demo_case2_dual_arm_coordination.py`)

**功能**：
- 机器人双臂执行协调动作（双手合十 ↔ 展开）
- 实时显示动作状态信息
- 相机数据读取和显示

**特点**：
- 展示更复杂的双臂协调控制
- 多个关节同时控制（肩部、肘部、腕部）
- 在相机视图中显示当前动作阶段

**运行方式**：
```bash
python demo_case2_dual_arm_coordination.py
```

**关键代码片段**：
- 协调控制：左臂和右臂镜像运动
- 多关节控制：同时控制肩部、肘部、腕部关节
- 状态显示：在相机视图中显示"双手合十"或"双手展开"

---

### 案例3：抓取动作演示 (`demo_case3_gripper_action.py`)

**功能**：
- 机器人执行抓取动作（夹爪开合）
- 双臂移动到抓取姿态
- 相机数据读取，显示夹爪状态

**特点**：
- 展示夹爪控制
- 包含左爪和右爪的控制
- 相机视图中显示夹爪状态（张开/闭合）和颜色指示器

**运行方式**：
```bash
python demo_case3_gripper_action.py
```

**关键代码片段**：
- 夹爪控制：`JawBlock01_Joint`, `JawBlock02_Joint` (右爪)
- 夹爪控制：`JawBlock03_Joint`, `JawBlock04_Joint` (左爪)
- 状态指示：绿色圆点表示张开，红色圆点表示闭合

---

### 案例4：多相机视角 (`demo_case4_multi_camera.py`)

**功能**：
- 在机器人多个部位安装相机（头部、左腕、右腕）
- 同时读取多个视角的数据
- 在窗口中并排显示多个相机视图

**特点**：
- 展示多相机设置方法
- 同时读取多个相机数据
- 多视角并排显示

**运行方式**：
```bash
python demo_case4_multi_camera.py
```

**关键代码片段**：
- 多相机安装：头部、左腕、右腕各一个相机
- 数据读取：`read_all_cameras()` 同时读取所有相机
- 视图拼接：使用 OpenCV 将多个视图并排显示

---

## 通用功能说明

### 1. 场景设置

所有案例都包含以下场景设置：
- 添加默认地面 (`world.scene.add_default_ground_plane()`)
- 添加平行光照明 (`UsdLux.DistantLight`)

### 2. 机器人加载

```python
# 加载 USD 文件
add_reference_to_stage(usd_path=USD_PATH, prim_path=ROBOT_PRIM_PATH)

# 创建机器人对象
robot = Robot(prim_path=ROBOT_PRIM_PATH, name="brx_robot")
world.scene.add(robot)
world.reset()
```

### 3. 相机设置

```python
from omni.isaac.sensor import Camera

camera = Camera(
    prim_path=camera_path,
    position=np.array([0.2, 0.0, 0.05]),  # 相机位置
    frequency=30,                          # 帧率
    resolution=(640, 480),                 # 分辨率
    orientation=np.array([1, 0, 0, 0])    # 朝向（四元数）
)
camera.initialize()
```

### 4. 相机数据读取

```python
# 读取 RGBA 格式图像
rgba = camera.get_rgba()

# 转换为 BGR 格式（OpenCV 使用）
img_bgr = cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
```

### 5. 动作控制

```python
from omni.isaac.core.utils.types import ArticulationAction

# 获取当前关节位置
full_pos = robot.get_joint_positions()

# 修改特定关节位置
full_pos[joint_index] = new_position

# 应用动作
action = ArticulationAction(joint_positions=full_pos)
robot.apply_action(action)
```

## 使用建议

1. **从案例1开始**：如果您是第一次使用，建议从案例1开始，了解基本的仿真流程。

2. **逐步学习**：按照案例1 → 案例2 → 案例3 → 案例4的顺序学习，每个案例都在前一个的基础上增加了新功能。

3. **修改参数**：
   - 调整动作速度：修改正弦波的频率（如 `step * 0.05` 中的 `0.05`）
   - 调整动作幅度：修改正弦波的幅度（如 `* 0.5` 中的 `0.5`）
   - 调整相机位置：修改 `position` 参数
   - 调整相机分辨率：修改 `resolution` 参数

4. **调试技巧**：
   - 如果相机画面是黑的，检查光照设置
   - 如果找不到链接，检查 USD 文件中的链接名称
   - 如果动作不流畅，检查 `world.step(render=True)` 是否在循环中

## 常见问题

### Q: 相机画面是黑色的？
A: 检查以下几点：
- 光照强度是否足够（`CreateIntensityAttr(1500)`）
- 相机位置是否合理（不要埋在模型内部）
- 相机朝向是否正确

### Q: 找不到链接路径？
A: 使用以下代码查找链接：
```python
stage = get_current_stage()
for prim in stage.Traverse():
    print(prim.GetPath())  # 打印所有路径，找到您需要的链接
```

### Q: 动作执行不流畅？
A: 确保：
- `world.step(render=True)` 在循环中每帧都调用
- 相机数据读取不要太频繁（如每10步读取一次）
- 动作计算不要太复杂

### Q: 如何退出程序？
A: 
- 在相机窗口中按 'q' 键
- 或者关闭 Isaac Sim 窗口

## 下一步

完成这些案例后，您可以：
1. 尝试修改动作模式，创建自己的动作序列
2. 添加更多相机（如手部相机、侧面相机等）
3. 集成到 WebSocket 通信系统中（参考 `sim_client_ws.py`）
4. 添加物体到场景中，实现抓取任务

---

**祝您学习愉快！**


