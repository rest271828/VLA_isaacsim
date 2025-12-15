import asyncio
import websockets
import json
import numpy as np

# 配置
PORT = 8765
ACTION_DIM = 16   # 您的机器人: 7左臂 + 1左爪 + 7右臂 + 1右爪
HORIZON = 50      # Pi 0 的标准预测步长 [cite: 240, 299]

async def echo(websocket):
    print(">>> 新客户端已连接!")
    try:
        async for message in websocket:
            # 1. 接收并解析输入 (Input of Pi*0.pdf [cite: 48])
            data = json.loads(message)
            
            # 简单的校验打印
            if "images" in data:
                print(f"收到指令: {data.get('prompt', 'No prompt')}")
                print(f"收到图片: {list(data['images'].keys())}")
            
            # 2. 模拟推理生成动作 (Action of Pi.pdf [cite: 302, 325])
            # 生成一个 (50, 16) 的正弦波动作序列，模拟时间上的连续性
            actions = []
            t_start = np.random.rand() * 10
            
            for i in range(HORIZON):
                # 模拟一个平滑的轨迹
                t = t_start + i * 0.1
                # 生成 16 维向量
                step_action = np.zeros(ACTION_DIM)
                
                # 让左臂(索引1)和右臂(索引9)反向摆动
                step_action[1] = np.sin(t) * 0.5
                step_action[9] = np.cos(t) * 0.5
                
                actions.append(step_action.tolist())
            
            # 3. 构造返回包
            response = {
                "actions": actions, # shape: (50, 16)
                "policy_timing": {"inference_time": 0.05}
            }
            
            # 4. 发送回客户端
            await websocket.send(json.dumps(response))
            print(f"已发送 Action Chunk, 形状: ({len(actions)}, {len(actions[0])})")

    except websockets.exceptions.ConnectionClosed:
        print("客户端断开连接")

async def main():
    print(f"OpenPi Mock Server (WebSocket) 启动于 ws://localhost:{PORT}")
    async with websockets.serve(echo, "0.0.0.0", PORT):
        await asyncio.Future()  # run forever

if __name__ == "__main__":
    asyncio.run(main())