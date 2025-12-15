import numpy as np

class WaveController:
    """
    挥手控制器
    让机器人左右手臂做正弦波挥手动作
    """
    def step(self, robot, step_count):
        # 获取当前所有关节位置
        pos = robot.get_positions().copy()  # 使用 copy() 避免修改原始数组

        # 计算正弦波值
        wave = np.sin(step_count * 0.05) * 0.5

        # 更新左臂关节位置
        for idx in robot.dof_indices["left_arm"]:
            pos[idx] = wave

        # 更新右臂关节位置（相反方向）
        for idx in robot.dof_indices["right_arm"]:
            pos[idx] = -wave

        # 应用动作
        robot.apply_action(pos)

class HoldController:
    """
    保持控制器
    保持机器人当前姿态不变
    """
    def __init__(self):
        self.ref = None

    def step(self, robot, step_count):
        # 第一次调用时，记录当前位置作为参考
        if self.ref is None:
            self.ref = robot.get_positions().copy()
        # 持续应用参考位置
        robot.apply_action(self.ref)

class IdleController:
    """
    空闲控制器
    不执行任何动作
    """
    def step(self, robot, step_count):
        pass