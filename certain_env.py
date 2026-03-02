import gymnasium as gym
from gymnasium import spaces
import numpy as np
import pygame
import random

class ComplexGridWorld(gym.Env):
    """
    自定义的高复杂度单车确定性路径规划环境
    
    动作空间 (Action Space): 离散，0:上, 1:下, 2:左, 3:右
    观测空间 (Observation Space): 字典，包含智能体位置、目标位置和全图障碍物信息
    """
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 10}

    def __init__(self, grid_size=40, render_mode=None):
        super().__init__()
        self.grid_size = grid_size  # 地图尺寸 N x N
        self.cell_size = 15         # 渲染时每个格子的像素大小
        self.window_size = self.grid_size * self.cell_size
        self.render_mode = render_mode
        self.window = None
        self.clock = None

        # 定义动作空间：上下左右
        self.action_space = spaces.Discrete(4)

        # 定义观测空间：这是一个字典，方便算法获取所有必要信息
        self.observation_space = spaces.Dict({
            "agent": spaces.Box(0, grid_size - 1, shape=(2,), dtype=int), # 智能体坐标 (x, y)
            "target": spaces.Box(0, grid_size - 1, shape=(2,), dtype=int), # 目标坐标 (x, y)
            "grid": spaces.Box(0, 1, shape=(grid_size, grid_size), dtype=int) # 地图矩阵 (0:空地, 1:障碍)
        })

        # 动作映射
        self._action_to_direction = {
            0: np.array([-1, 0]), # 上 (行减)
            1: np.array([1, 0]),  # 下 (行加)
            2: np.array([0, -1]), # 左 (列减)
            3: np.array([0, 1]),  # 右 (列加)
        }
        
        # 初始化内部状态
        self._agent_location = None
        self._target_location = None
        self._grid_map = None

    def _get_obs(self):
        """返回当前的观测信息"""
        return {
            "agent": self._agent_location,
            "target": self._target_location,
            "grid": self._grid_map
        }

    def _get_info(self):
        """返回辅助信息，比如当前距离目标的曼哈顿距离"""
        return {
            "distance": np.linalg.norm(self._agent_location - self._target_location, ord=1)
        }

    def reset(self, seed=None, options=None):
        """
        重置环境：
        1. 重新生成复杂的障碍物地图
        2. 随机放置起点和终点（保证不在障碍物上）
        """
        super().reset(seed=seed)
        
        # 1. 初始化全零地图
        self._grid_map = np.zeros((self.grid_size, self.grid_size), dtype=int)
        
        # 2. 生成高复杂度障碍物 (模拟城市/仓储环境)
        self._generate_complex_obstacles()

        # 3. 随机放置智能体（必须在空地上）
        while True:
            self._agent_location = self.np_random.integers(0, self.grid_size, size=2, dtype=int)
            if self._grid_map[tuple(self._agent_location)] == 0:
                break

        # 4. 随机放置目标（必须在空地上，且不能与智能体重合）
        while True:
            self._target_location = self.np_random.integers(0, self.grid_size, size=2, dtype=int)
            if self._grid_map[tuple(self._target_location)] == 0:
                if not np.array_equal(self._target_location, self._agent_location):
                    break

        observation = self._get_obs()
        info = self._get_info()

        if self.render_mode == "human":
            self._render_frame()

        return observation, info

    def _generate_complex_obstacles(self):
        """
        生成复杂障碍物的逻辑：
        类型1：随机矩形块（模拟建筑、货架区）
        类型2：随机线条（模拟墙壁、栅栏）
        """
        num_obstacles = int(self.grid_size ** 2 * 0.3) # 约30%的区域是障碍物
        
        # --- 类型1：生成随机矩形块 ---
        for _ in range(30): # 尝试生成30个矩形块
            w = self.np_random.integers(2, 8)
            h = self.np_random.integers(2, 8)
            r = self.np_random.integers(1, self.grid_size - h - 1)
            c = self.np_random.integers(1, self.grid_size - w - 1)
            self._grid_map[r:r+h, c:c+w] = 1

        # --- 类型2：生成随机线条（增加迷宫感） ---
        for _ in range(20):
            length = self.np_random.integers(5, 15)
            start_r = self.np_random.integers(1, self.grid_size - 1)
            start_c = self.np_random.integers(1, self.grid_size - 1)
            direction = self.np_random.choice(['hor', 'ver'])
            
            if direction == 'hor':
                end_c = min(start_c + length, self.grid_size - 1)
                self._grid_map[start_r, start_c:end_c] = 1
            else:
                end_r = min(start_r + length, self.grid_size - 1)
                self._grid_map[start_r:end_r, start_c] = 1
                
        # --- 边界墙（强制封闭环境）---
        # 虽然grid逻辑自带边界检查，但视觉上加一圈墙更像真实环境
        self._grid_map[0, :] = 1
        self._grid_map[-1, :] = 1
        self._grid_map[:, 0] = 1
        self._grid_map[:, -1] = 1

    def step(self, action):
        """
        执行一步动作
        确定性逻辑：
        - 如果撞墙/出界：位置不变
        - 否则：移动到新位置
        """
        direction = self._action_to_direction[action]
        # 计算预期新位置
        new_location = self._agent_location + direction
        
        # 检查是否出界
        if (new_location[0] < 0 or new_location[0] >= self.grid_size or
            new_location[1] < 0 or new_location[1] >= self.grid_size):
            valid_move = False
        # 检查是否撞到障碍物
        elif self._grid_map[tuple(new_location)] == 1:
            valid_move = False
        else:
            valid_move = True

        # 更新位置（确定性环境，如果合法必然移动）
        if valid_move:
            self._agent_location = new_location

        # 检查是否到达终点
        terminated = np.array_equal(self._agent_location, self._target_location)
        
        # 奖励函数设计
        if terminated:
            reward = 100.0  # 到达终点奖励
        else:
            reward = -0.1   # 每步惩罚（鼓励最短路径）
            if not valid_move:
                reward = -0.5 # 撞墙额外小惩罚（可选，辅助训练）

        observation = self._get_obs()
        info = self._get_info()

        if self.render_mode == "human":
            self._render_frame()

        return observation, reward, terminated, False, info

    def render(self):
        if self.render_mode == "rgb_array":
            return self._render_frame()

    def _render_frame(self):
        if self.window is None and self.render_mode == "human":
            pygame.init()
            pygame.display.init()
            self.window = pygame.display.set_mode((self.window_size, self.window_size))
        if self.clock is None and self.render_mode == "human":
            self.clock = pygame.time.Clock()

        canvas = pygame.Surface((self.window_size, self.window_size))
        canvas.fill((255, 255, 255)) # 背景白

        # 绘制网格线和障碍物
        for r in range(self.grid_size):
            for c in range(self.grid_size):
                rect = pygame.Rect(c * self.cell_size, r * self.cell_size, self.cell_size, self.cell_size)
                
                # 绘制障碍物 (黑色)
                if self._grid_map[r, c] == 1:
                    pygame.draw.rect(canvas, (0, 0, 0), rect)
                else:
                    # 绘制淡淡的网格线
                    pygame.draw.rect(canvas, (200, 200, 200), rect, 1)

        # 绘制目标 (绿色圆)
        target_pos = (self._target_location[1] * self.cell_size + self.cell_size // 2, 
                      self._target_location[0] * self.cell_size + self.cell_size // 2)
        pygame.draw.circle(canvas, (0, 255, 0), target_pos, self.cell_size // 2.5)

        # 绘制智能体 (蓝色方块)
        agent_pos = (self._agent_location[1] * self.cell_size + self.cell_size // 2, 
                     self._agent_location[0] * self.cell_size + self.cell_size // 2)
        
        # 绘制车身
        agent_rect = pygame.Rect(
            self._agent_location[1] * self.cell_size + 2, 
            self._agent_location[0] * self.cell_size + 2, 
            self.cell_size - 4, self.cell_size - 4
        )
        pygame.draw.rect(canvas, (0, 0, 255), agent_rect)

        if self.render_mode == "human":
            self.window.blit(canvas, canvas.get_rect())
            pygame.event.pump()
            pygame.display.update()
            self.clock.tick(self.metadata["render_fps"])
        else:
            return np.transpose(
                np.array(pygame.surfarray.pixels3d(canvas)), axes=(1, 0, 2)
            )

    def close(self):
        if self.window is not None:
            pygame.display.quit()
            pygame.quit()

# ------------------------------------------------------------------
# 测试代码：随机移动演示
# ------------------------------------------------------------------
if __name__ == "__main__":
    # 创建环境，设定渲染模式为 human 可以在屏幕看到
    env = ComplexGridWorld(grid_size=40, render_mode="human")
    
    # 尝试运行几个 episode
    for episode in range(3):
        obs, info = env.reset()
        done = False
        step_count = 0
        print(f"Episode {episode + 1} Start. Target at: {obs['target']}")
        
        while not done:
            # 这里使用随机动作，实际使用时请替换为你的 A* 或 RL 算法
            action = env.action_space.sample() 
            
            obs, reward, terminated, truncated, info = env.step(action)
            done = terminated or truncated
            step_count += 1
            
            if done:
                print(f"Episode finished after {step_count} steps. Reached Target!")
                
    env.close()