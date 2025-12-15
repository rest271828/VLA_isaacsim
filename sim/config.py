
USD_PATH = "/home/rest1/Pi_0/BRXURDF0401/BRXURDF0401/BRXURDF0401.usd"
ROBOT_PRIM_PATH = "/World/BRXURDF0401"

JOINT_NAMES = {
    "left_arm": [
        "ArmL02_Joint", "ArmL03_Joint", "ArmL04_Joint", 
        "ArmL05_Joint", "ArmL06_Joint", "ArmL07_Joint", "ArmL08_Joint"
    ],
    "right_arm": [
        "ArmR02_Joint", "ArmR03_Joint", "ArmR04_Joint", 
        "ArmR05_Joint", "ArmR06_Joint", "ArmR07_Joint", "ArmR08_Joint"
    ],
    "head": [
        "Head02_Link", "Head03_Link"
    ],
}

#控制模式
CONTROL_MODE = "wave" # wave: 挥手动作, | "idle": 空闲动作 | 