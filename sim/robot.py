from omni.isaac.core.robots import Robot
from sim.config import JOINT_NAMES, ROBOT_PRIM_PATH

class BRXRobot:
    def __init__(self, world):
        self.robot = Robot(
            prim_path=ROBOT_PRIM_PATH,
            name="brx_robot"
        )
        world.scene.add(self.robot)
        world.reset()

        self._map_dofs()

    def _map_dofs(self):
        """映射关节名称到索引"""
        dof_names = self.robot.dof_names
        self.dof_indices = {}

        for group, names in JOINT_NAMES.items():
            self.dof_indices[group] = [
                dof_names.index(n) for n in names if n in dof_names
            ]

    def get_positions(self, group=None):
        """
        获取关节位置
        
        Args:
            group: 可选，关节组名称（如 "left_arm", "right_arm"）
                  如果为 None，返回所有关节位置
        
        Returns:
            numpy.ndarray: 关节位置数组
        """
        all_positions = self.robot.get_joint_positions()
        if group is None:
            return all_positions
        else:
            return all_positions[self.dof_indices[group]]

    def set_position(self, group, position):
        """
        设置指定组的关节位置
        
        Args:
            group: 关节组名称
            position: 关节位置值或数组
        """
        # 获取当前所有关节位置
        all_positions = self.robot.get_joint_positions()
        
        # 更新指定组的关节位置
        indices = self.dof_indices[group]
        if isinstance(position, (int, float)):
            # 如果是单个值，应用到该组所有关节
            all_positions[indices] = position
        else:
            # 如果是数组，应用到对应关节
            all_positions[indices] = position
        
        # 应用更新后的位置
        self.apply_action(all_positions)

    def apply_action(self, position):
        """
        应用关节动作
        
        Args:
            position: 关节位置数组
        """
        from omni.isaac.core.utils.types import ArticulationAction
        action = ArticulationAction(joint_positions=position)
        self.robot.apply_action(action)