import gymnasium as gym
from gymnasium import spaces
import numpy as np
import math
import pyglet
from pyglet import shapes
import time
import os


class ComplexPathPlanningEnv(gym.Env):
    """
    单智能体二维确定性路径规划环境 (复杂地图版)
    
    特性:
    - 空间: 100x100 连续区域
    - 动力学: 单车模型 (Unicycle Model), 严格确定性
    - 地图: 仿照参考图片风格的复杂栅格地图
    - 渲染: Pyglet 实现, 支持车身旋转可视化
    """
    
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 10}

    def __init__(self, map_matrix=None, render_mode=None, start_pos=None, target_pos=None):
        super(ComplexPathPlanningEnv, self).__init__()
        
        self.render_mode = render_mode
        self.window = None
        self.batch = None

        # --- 2. 绘图与轨迹相关变量 [修正] ---
        self.trajectory = []         # 记录实际走过的轨迹 (实线)
        self.planned_path = None     # 记录算法规划的路径 (虚线)
        self.dashed_lines_cache = [] # [修正] 初始化虚线缓存列表，防止报错
        
        self.default_start_pos = np.array(start_pos, dtype=np.float32) if start_pos is not None else None
        self.default_target_pos = np.array(target_pos, dtype=np.float32) if target_pos is not None else None

        # --- 1. 环境基本参数 ---
        self.width = 100.0
        self.height = 100.0
        self.agent_size = 2.0  # 智能体边长 (正方形)
        self.collision_threshold = self.agent_size / 2.0 + 0.5 # 碰撞判定阈值
        self.dt = 0.5 # 时间步长
        
        # --- 2. 地图生成 ---
        # 生成一个复杂的、密度均匀的 100x100 栅格地图
        if map_matrix is None:
            # self.map_matrix = self._generate_complex_map()
            self.map_matrix = self._generate_multi_chamber_map()
            # self.map_matrix = self._generate_realistic_warehouse_map()
        else:
            self.map_matrix = map_matrix
            
        # --- 3. 动作空间 ---
        # [线速度 v, 角速度 w]
        # v range: [0, 2.0], w range: [-1.0, 1.0] (弧度/秒)
        # self.action_space = spaces.Box(
        #     low=np.array([0.0, -1.0], dtype=np.float32), 
        #     high=np.array([1.0, 1.0], dtype=np.float32), 
        #     shape=(2,), 
        #     dtype=np.float32
        # )

        # 修改后 (允许速度 v 为负数，即倒车)
        self.action_space = spaces.Box(
            low=np.array([-1.0, -1.0], dtype=np.float32), 
            high=np.array([2.0, 1.0], dtype=np.float32), 
            shape=(2,), 
            dtype=np.float32
        )

        # --- 4. 状态空间 (Observation Space) ---
        # 设计思路: 结合绝对定位(用于规划)和相对感知(用于避障)
        # 组成: [agent_x, agent_y, cos(theta), sin(theta), target_dist, target_angle, ...16线激光雷达]
        # 总维度: 6 + 16 = 22
        self.lidar_rays = 16
        self.lidar_range = 30.0
        
        # 定义观测空间的上下界
        low_obs = np.array([0, 0, -1, -1, 0, -np.pi] + [0]*self.lidar_rays)
        high_obs = np.array([self.width, self.height, 1, 1, np.sqrt(self.width**2+self.height**2), np.pi] + [self.lidar_range]*self.lidar_rays)
        
        self.observation_space = spaces.Box(low=low_obs, high=high_obs, dtype=np.float32)

        # --- 5. 内部状态变量 ---
        self.agent_pos = np.zeros(2) # [x, y]
        self.agent_dir = 0.0         # headings (rad)
        self.target_pos = np.zeros(2)# [x, y]
        self.trajectory = []         # 记录轨迹用于渲染
        self.current_step = 0
        self.max_steps = 1000

    def set_planned_path(self, path):
        """
        [新增] 设置规划路径，用于渲染时的虚线显示
        :param path: numpy array shape (N, 2)
        """
        self.planned_path = path

    def _draw_dashed_line(self, p1, p2, color=(0, 200, 0), width=2, dash_length=8, gap_length=6):
        """绘制虚线辅助函数"""
        total_dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        if total_dist == 0: return

        dx = (p2[0] - p1[0]) / total_dist
        dy = (p2[1] - p1[1]) / total_dist
        
        current_dist = 0
        while current_dist < total_dist:
            start_x = p1[0] + dx * current_dist
            start_y = p1[1] + dy * current_dist
            
            end_dist = min(current_dist + dash_length, total_dist)
            end_x = p1[0] + dx * end_dist
            end_y = p1[1] + dy * end_dist
            
            # 绘制实线段
            line = shapes.Line(start_x, start_y, end_x, end_y, width=width, color=color, batch=self.batch)
            # [关键] 将线段对象存入缓存，防止被Python垃圾回收导致不显示
            self.dashed_lines_cache.append(line)
            
            current_dist += (dash_length + gap_length)

    # MAP1
    def _generate_complex_map(self):
        """
        生成参考图片风格的复杂地图 (100x100 Grid)
        特点: 包含不规则房间、长走廊、T型/L型障碍、散点障碍
        """
        grid = np.zeros((100, 100), dtype=np.int8)
        
        # 1. 封闭四周墙壁
        grid[0, :] = 1; grid[-1, :] = 1
        grid[:, 0] = 1; grid[:, -1] = 1
        
        # 2. 绘制左侧区域 (类似图片的左侧大块和垂直条)
        grid[20:60, 10:15] = 1  # 垂直长墙
        # grid[30:40, 10:30] = 1  # 横向连接块
        grid[30:40, 10:25] = 1  # 横向连接块

        grid[60:70, 15:25] = 1  # 散落块
        # grid[80:90, 15:25] = 1
        
        # 3. 绘制上方区域 (类似图片的顶部不规则结构)
        grid[10:20, 40:50] = 1
        grid[10:15, 60:80] = 1
        grid[20:35, 70:90] = 1  # 右上角大块
        grid[10:20, 25:30] = 1
        
        # 4. 绘制中部区域 (复杂的迷宫结构)
        grid[40:45, 40:70] = 1  # 横条
        grid[55:60, 45:75] = 1  # 平行横条
        grid[40:60, 65:70] = 1  # 垂直连接
        
        # 5. 绘制右侧及右下 (U型陷阱)
        grid[50:80, 85:90] = 1  # 右侧垂直条
        grid[75:85, 70:85] = 1  # 右下块
        
        # 6. 绘制左下区域 (房间结构)
        grid[70:95, 10:40] = 1  # 大填充
        grid[75:90, 15:35] = 0  # 挖空内部形成房间
        grid[75:80, 35:40] = 0  # 开口
        
        # 7. 散落的小障碍物 (增加密度均匀性)
        obstacles = [
            (25, 35), (70, 55), (90, 20), (50, 25), (65, 80), (15, 80), (90, 60)
        ]
        # (90, 55), (82, 46)
        for (r, c) in obstacles:
            grid[r:r+3, c:c+3] = 1

        return grid
    
    # map2
    def _generate_multi_chamber_map(self):
        """
        [对比地图 3] 多居室与瓶颈走廊混合迷宫 (100x100 Grid)
        特点: 包含多个带有狭窄出口的半封闭房间，以及错位交汇的挡墙。
        挑战: 考验算法寻找关键节点(出口)的能力，极大增加了路径的拓扑深度。
        """
        grid = np.zeros((100, 100), dtype=np.int8)
        
        # 1. 封闭四周墙壁
        grid[0, :] = 1; grid[-1, :] = 1
        grid[:, 0] = 1; grid[:, -1] = 1
        
        # 2. 十字形主干挡墙 (带有错位的缺口)
        grid[48:53, 0:75] = 1     # 中部横墙，最右侧留出大通道
        grid[0:48, 45:50] = 1     # 上半部竖墙
        grid[15:28, 45:50] = 0    # 在上半部竖墙挖一个门
        grid[48:53, 15:30] = 0
        grid[30:35, 15:30] = 1
        
        grid[53:100, 30:35] = 1   # 下半部竖墙
        grid[70:88, 30:35] = 0    # 在下半部竖墙挖一个门
        
        # 3. 左上角象限：倒L型陷阱与障碍
        grid[15:20, 15:35] = 1
        grid[20:48, 30:35] = 1
        
        # 4. 右上角象限：不规则带门房间
        grid[10:35, 65:90] = 1
        grid[15:30, 70:85] = 0    # 内部挖空
        grid[30:35, 72:83] = 0    # 朝下开门
        
        
        # 5. 左下角象限：折线走廊干扰
        grid[65:70, 15:30] = 1
        grid[80:85, 15:25] = 1
        
        # 6. 右下角象限：密集的T型结构
        grid[65:85, 60:65] = 1
        grid[72:77, 65:80] = 1
        
        # 7. 散落块状障碍物 (增加路径曲折度)
        obstacles = [(0, 30), (60, 0), (60, 45), (60, 85), (85, 50), (80, 80),
                     (13, 18), (33, 3)]

        # , (35, 60)
        for (r, c) in obstacles:
            grid[r:r+4, c:c+4] = 1
            
        return grid
    
    # MAP3
    def _generate_realistic_warehouse_map(self):
        """
        [对比地图 6] 现代物流仓储中心地图 (复杂增强版 - 100x100 Grid)
        风格特点: 质检室完全贴合边界，内部结构迷宫化；货架区增加死胡同盲端；增加大尺寸不规则障碍物。
        挑战维度: 考验算法在拥有巨大内部空间的房间内如何逃逸，以及面对死胡同陷阱时的全局重规划能力。
        """
        grid = np.zeros((100, 100), dtype=np.int8)

        # 1. 封闭四周边界墙壁 (代表厂房绝对外墙)
        grid[0:2, :] = 1; grid[-2:, :] = 1
        grid[:, 0:2] = 1; grid[:, -2:] = 1

        # ===================================================
        # 区域 A: 左下角 (2:45, 2:45) - 质检/分拣半封闭作业室 (完全贴边)
        # ===================================================
        # 建立房间外墙 (直接从坐标 2 开始，与地图外墙完美融合)
        grid[2:45, 2:45] = 1          
        # 挖空内部空间，留出宽敞的活动区
        grid[4:42, 4:42] = 0          
        
        # [修改要求]: 增加开口宽度 (宽度设为 10，方便车辆大角度进出)
        grid[42:45, 25:35] = 0          # 朝上的北门 (通向主干道)
        grid[10:30, 42:45] = 0          # 朝右的东门 (通向传送带区)
        
        # [复杂化]: 房间内部增加复杂的流水线布局 (形成房内微型迷宫)
        grid[15:35, 15:20] = 1          # 竖向大型工作台
        grid[15:20, 20:30] = 1          # 横向工作台 (与竖向相连，形成倒 L 型屏障)
        grid[32:37, 30:35] = 1          # 独立的终端检测台

        # ===================================================
        # 区域 B: 上半部 (55:90, 15:90) - 高密度阵列式重型货架 (带死胡同)
        # ===================================================
        # 放置宽度为 6 的重型货架
        for c in range(15, 90, 15):
            grid[60:95, c:c+6] = 1      
            
        # [复杂化]: 封堵部分通道的两端，制造“死胡同”陷阱，防止算法无脑穿透
        grid[60:63, 21:30] = 1          # 封堵第 1 条通道的顶部
        grid[92:95, 36:45] = 1          # 封堵第 2 条通道的底部
        grid[60:63, 66:75] = 1          # 封堵第 4 条通道的顶部

        # ===================================================
        # 区域 C: 右下角 (2:45, 65:85) - L 型自动化传送带系统
        # ===================================================
        grid[2:50, 65:70] = 1           # 传送带主干 (南-北走向)
        grid[40:45, 70:80] = 1          # 传送带分支 (西-东走向，形成 L 型折角)
        
        # 宽阔的 AGV 穿越通道 (过桥区)
        grid[25:35, 65:70] = 0          

        # ===================================================
        # 区域 D: 主干道散落障碍物 (模拟临时堆放的大型托盘)
        # ===================================================
        # 障碍物尺寸增大到 4x4，分布在核心必经之路上
        pallets = [
            (51, 8), (51, 30), (48, 50), (51, 85),  # 截断中央主干道的货物
            (25, 52), (10, 55),                      # 质检室门外与货架之间的阻挡
            (12, 80), (25, 85),                       # 右侧装卸区的货物
            (70, 90)
        ]
        for (r, c) in pallets:
            grid[r:r+4, c:c+4] = 1

        return grid

    # MAP2
    # def _generate_complex_map(self):
    #     """
    #     [简化版] 几何风格地图 (100x100 Grid)
    #     保留了分区设计，但降低了障碍物密度，拓宽了通道。
    #     """
    #     grid = np.zeros((100, 100), dtype=np.int8)
        
    #     # 1. 封闭四周墙壁 (保持不变)
    #     grid[0, :] = 1; grid[-1, :] = 1
    #     grid[:, 0] = 1; grid[:, -1] = 1
        
    #     # --- 区域 A (左上): "稀疏矩阵" (Sparse Matrix) ---
    #     # 简化点：增大了间隔 (step 12)，减少了柱子数量，通过更容易
    #     for r in range(12, 45, 12):
    #         for c in range(12, 45, 12):
    #             grid[r:r+4, c:c+4] = 1

    #     # --- 区域 B (右上): "宽敞U型房" (The Big U) ---
    #     # 简化点：去掉了螺旋内部的障碍，变成一个简单的开口朝下的房间
    #     # 外框
    #     grid[10:45, 60:90] = 1
    #     # 挖空内部
    #     grid[15:40, 65:85] = 0
    #     # 下方开口 (加宽)
    #     grid[40:45, 70:80] = 0

    #     # --- 区域 C (左下): "虚线阻拦" (Dashed Diagonal) ---
    #     # 简化点：不再是连续的墙，而是断续的方块，中间有缝隙可穿过
    #     for i in range(4):
    #         r = 60 + i * 8
    #         c = 15 + i * 8
    #         # 每个方块大小 5x5
    #         grid[r:r+5, c:c+5] = 1

    #     # --- 区域 D (右下): "双杠通道" (Parallel Bars) ---
    #     # 简化点：横墙减少到2道，且留出的通道非常宽敞
    #     # 上方横条 (开口在右)
    #     grid[60:64, 55:90] = 1
    #     grid[60:64, 80:90] = 0 
        
    #     # 下方横条 (开口在左)
    #     grid[80:84, 55:90] = 1
    #     grid[80:84, 55:65] = 0

    #     # --- 中心障碍 ---
    #     # 稍微缩小一点，作为一个简单的环岛中心
    #     grid[48:52, 48:52] = 1

    #     return grid


    def reset(self, seed=None, options=None):
        """
        重置环境
        优先级: options中的坐标 > __init__中的默认坐标 > 随机生成
        """
        super().reset(seed=seed)
        
        start_pos = None
        target_pos = None

        # 1. 检查 options 参数
        if options is not None:
            start_pos = options.get('start_pos')
            target_pos = options.get('target_pos')
        
        # 2. 检查类默认参数
        if start_pos is None and self.default_start_pos is not None:
            start_pos = self.default_start_pos
        if target_pos is None and self.default_target_pos is not None:
            target_pos = self.default_target_pos

        # 3. 设置起点
        if start_pos is not None:
            self.agent_pos = np.array(start_pos, dtype=np.float32)
            # 安全检查：如果指定的起点在障碍物内，打印警告但不崩溃(供调试)
            if self._check_collision(self.agent_pos):
                print(f"Warning: Specified start position {self.agent_pos} is in collision!")
        else:
            self.agent_pos = self._sample_free_pos()

        # 4. 设置终点
        if target_pos is not None:
            self.target_pos = np.array(target_pos, dtype=np.float32)
            if self._check_collision(self.target_pos):
                print(f"Warning: Specified target position {self.target_pos} is in collision!")
        else:
            # 随机采样直到满足距离要求
            while True:
                candidate = self._sample_free_pos()
                if np.linalg.norm(self.agent_pos - candidate) > 40.0:
                    self.target_pos = candidate
                    break
        
        self.agent_dir = 0.0
        self.trajectory = [self.agent_pos.copy()]
        self.current_step = 0
        
        obs = self._get_obs()
        info = self._get_info()
        
        if self.render_mode == "human":
            self.render()
            
        return obs, info

    def step(self, action):
        """
        执行一步动作 (严格确定性)
        Physics: Unicycle Model (dx = v*cos(theta), dy = v*sin(theta))
        """
        self.current_step += 1
        
        # 1. 动作截断与解析
        v = np.clip(action[0], 0.0, 2.0)   # 线速度
        w = np.clip(action[1], -1.0, 1.0)  # 角速度
        
        # 2. 动力学更新 (Euler Integration)
        # 更新朝向
        self.agent_dir += w * self.dt
        # 归一化到 [-pi, pi]
        self.agent_dir = (self.agent_dir + np.pi) % (2 * np.pi) - np.pi
        
        # 更新位置
        dx = v * np.cos(self.agent_dir) * self.dt
        dy = v * np.sin(self.agent_dir) * self.dt
        new_pos = self.agent_pos + np.array([dx, dy])
        
        # 3. 碰撞检测与边界检测
        terminated = False
        collision = self._check_collision(new_pos)
        
        # 4. 奖励计算
        dist_to_target = np.linalg.norm(new_pos - self.target_pos)
        prev_dist = np.linalg.norm(self.agent_pos - self.target_pos)
        
        reward = -0.1 # 基础步数惩罚
        
        # 启发式奖励 (Shaping Reward): 靠近目标给正向奖励
        reward += (prev_dist - dist_to_target) * 2.0
        
        if collision:
            reward += -100.0
            terminated = True
            # 碰撞后位置不更新 (或可视作停在障碍物边缘)
        elif dist_to_target < 2.0: # 到达目标阈值
            reward += 100.0
            terminated = True
            self.agent_pos = new_pos
        else:
            self.agent_pos = new_pos
            
        # 5. 更新轨迹记录
        self.trajectory.append(self.agent_pos.copy())
        
        # 6. 超时截断
        truncated = False
        if self.current_step >= self.max_steps:
            truncated = True
            
        obs = self._get_obs()
        info = self._get_info()
        
        return obs, reward, terminated, truncated, info

    def _sample_free_pos(self):
        """采样一个不在障碍物内的坐标"""
        while True:
            # 留出边缘缓冲
            x = self.np_random.uniform(2.0, self.width - 2.0)
            y = self.np_random.uniform(2.0, self.height - 2.0)
            if not self._check_collision(np.array([x, y])):
                return np.array([x, y])

    def _check_collision(self, pos):
        """
        检测碰撞:
        1. 地图边界
        2. 栅格障碍物 (考虑智能体体积)
        """
        # 边界检测
        if pos[0] < 0 or pos[0] >= self.width or pos[1] < 0 or pos[1] >= self.height:
            return True
            
        # 障碍物检测 (检测智能体中心及四个角)
        # 将连续坐标映射到离散栅格坐标
        r = self.agent_size / 2.0
        check_points = [
            pos, # 中心
            pos + np.array([r, r]),
            pos + np.array([r, -r]),
            pos + np.array([-r, r]),
            pos + np.array([-r, -r])
        ]
        
        for p in check_points:
            ix, iy = int(p[0]), int(p[1])
            # 安全索引保护
            ix = np.clip(ix, 0, 99)
            iy = np.clip(iy, 0, 99)
            
            # 注意: 这里假设 map_matrix[x, y] 对应坐标 (x, y)
            # 1 表示障碍物
            if self.map_matrix[ix, iy] == 1:
                return True
        return False

    def _get_obs(self):
        """
        获取观测向量
        包含: 自身姿态, 目标相对信息, 激光雷达扫描
        """
        # 1. 归一化位置信息
        pos_norm = self.agent_pos / 100.0
        
        # 2. 姿态的正弦余弦值
        heading = np.array([np.cos(self.agent_dir), np.sin(self.agent_dir)])
        
        # 3. 目标相对信息
        vec_to_target = self.target_pos - self.agent_pos
        dist = np.linalg.norm(vec_to_target)
        angle_to_target = math.atan2(vec_to_target[1], vec_to_target[0]) - self.agent_dir
        angle_to_target = (angle_to_target + np.pi) % (2 * np.pi) - np.pi # 归一化
        
        # 4. 激光雷达模拟 (Raycasting)
        lidar_data = self._simulate_lidar()
        
        obs = np.concatenate([
            self.agent_pos, # 绝对坐标 (方便传统算法使用)
            heading,
            self.target_pos,
            [dist, angle_to_target],
            lidar_data
        ]).astype(np.float32)
        
        return obs

    def _simulate_lidar(self):
        """模拟多线激光雷达"""
        readings = []
        angle_inc = (2 * np.pi) / self.lidar_rays
        
        for i in range(self.lidar_rays):
            angle = self.agent_dir + i * angle_inc
            # 步进检测
            dist = 0
            step = 1.0 # 精度
            hit = False
            
            cx, cy = self.agent_pos
            vx, vy = np.cos(angle), np.sin(angle)
            
            while dist < self.lidar_range:
                dist += step
                cx += vx * step
                cy += vy * step
                
                # 检查越界
                if cx < 0 or cx >= self.width or cy < 0 or cy >= self.height:
                    hit = True
                    break
                
                # 检查障碍
                if self.map_matrix[int(cx), int(cy)] == 1:
                    hit = True
                    break
            
            readings.append(dist if hit else self.lidar_range)
            
        return np.array(readings)

    def _get_info(self):
        return {
            "map_matrix": self.map_matrix,
            "agent_pos": self.agent_pos,
            "target_pos": self.target_pos
        }

    def render(self):
        """
        使用 Pyglet 渲染环境
        特点: 
        1. 能够清晰绘制障碍物、轨迹
        2. 智能体绘制为正方形，并随方向旋转
        """
        if self.window is None:
            self.window = pyglet.window.Window(width=600, height=600, caption="Path Planning Env")
            self.batch = pyglet.graphics.Batch()

        self.window.dispatch_events()
        self.window.clear()
        
        # 缩放比例: 窗口600px / 地图100m = 6 px/m
        scale = 6.0
        
        # 1. 绘制白色背景
        bg = shapes.Rectangle(0, 0, 600, 600, color=(255, 255, 255), batch=self.batch)
        
        # 2. 绘制障碍物 (黑色/深灰)
        # 为了渲染性能，这里建议将连续的障碍物合并，但为简单起见，按格绘制
        obstacles = []
        rows, cols = self.map_matrix.shape
        for r in range(rows):
            for c in range(cols):
                if self.map_matrix[r, c] == 1:
                    # 注意: map_matrix索引与坐标系的对应关系
                    # 这里假设 map[x, y] 对应空间坐标 x, y
                    rect = shapes.Rectangle(
                        x=r*scale, y=c*scale, 
                        width=scale, height=scale, 
                        color=(50, 50, 50), batch=self.batch
                    )
                    obstacles.append(rect)
        
        # 3. 绘制目标 (绿色圆形)
        target = shapes.Circle(
            x=self.target_pos[0]*scale, 
            y=self.target_pos[1]*scale, 
            radius=2.5*scale, 
            color=(0, 200, 0), batch=self.batch
        )
        
        # 3. [虚线] 算法规划的路径 (绿色)
        if self.planned_path is not None and len(self.planned_path) > 1:
            for i in range(len(self.planned_path) - 1):
                w_p1 = self.planned_path[i]
                w_p2 = self.planned_path[i+1]
                s_p1 = (w_p1[0] * scale, w_p1[1] * scale)
                s_p2 = (w_p2[0] * scale, w_p2[1] * scale)
                self._draw_dashed_line(s_p1, s_p2, color=(0, 200, 0), width=2)

        # 4. 绘制轨迹 (蓝色线条)
        traj_lines = []
        if len(self.trajectory) > 1:
            for i in range(len(self.trajectory)-1):
                p1 = self.trajectory[i]
                p2 = self.trajectory[i+1]
                line = shapes.Line(
                    p1[0]*scale, p1[1]*scale, 
                    p2[0]*scale, p2[1]*scale, 
                    width=2, color=(100, 149, 237), batch=self.batch
                )
                traj_lines.append(line)
        
        # 5. 绘制智能体 (红色正方形，带旋转)
        # 手动计算旋转后的四个顶点坐标
        cx, cy = self.agent_pos[0] * scale, self.agent_pos[1] * scale
        half_size = (self.agent_size * scale) / 2
        theta = self.agent_dir
        
        # 原始顶点 (相对于中心)
        local_corners = [
            (half_size, half_size),
            (-half_size, half_size),
            (-half_size, -half_size),
            (half_size, -half_size)
        ]
        
        # 旋转并平移坐标
        poly_points = []
        cos_t = np.cos(theta)
        sin_t = np.sin(theta)

        for lx, ly in local_corners:
            # 旋转矩阵应用
            rx = lx * cos_t - ly * sin_t
            ry = lx * sin_t + ly * cos_t
            # 加上中心坐标
            poly_points.append( (cx + rx, cy + ry) )
            
        # 使用 polygon 绘制旋转后的正方形
        agent_poly = shapes.Polygon(
            *poly_points,  
            color=(0, 0, 255), 
            batch=self.batch
        )
        
        # 额外绘制一个黄色箭头指示方向
        tip_x = cx + (half_size * 1.5) * cos_t
        tip_y = cy + (half_size * 1.5) * sin_t
        dir_line = shapes.Line(cx, cy, tip_x, tip_y, width=2, color=(255, 255, 0), batch=self.batch)
        # ------------------------------------------------------------------

        self.batch.draw()
        self.window.flip()
        
        # 暂停
        time.sleep(0.1)

    def save_render(self, filename="result.png"):
        """
        [修复版] 截图功能：使用 PIL 保存，解决 Pyglet ctypes 报错问题
        """
        # 1. 确保窗口存在并渲染
        if self.window is None:
            self.render()
            
        try:
            # 尝试导入 PIL
            from PIL import Image
        except ImportError:
            print("错误: 保存截图需要安装 Pillow 库。请在终端运行: pip install pillow")
            return

        try:
            # 2. 获取 Pyglet 的颜色缓冲区
            buffer_manager = pyglet.image.get_buffer_manager()
            if buffer_manager:
                color_buffer = buffer_manager.get_color_buffer()
                
                # 3. 获取原始图像数据
                image_data = color_buffer.get_image_data()
                
                # 获取 RGBA 格式的字节流
                format_str = 'RGBA'
                pitch = image_data.width * len(format_str)
                # 获取原始字节数据
                raw_data = image_data.get_data(format_str, pitch)
                
                # 4. 使用 PIL 创建图片对象
                # 注意：Pyglet 的坐标原点在左下角，而 PIL 在左上角，所以需要上下翻转
                img = Image.frombytes(format_str, (image_data.width, image_data.height), raw_data)
                
                # 垂直翻转图片，否则保存出来的图是倒着的
                img = img.transpose(Image.FLIP_TOP_BOTTOM)
                
                # 5. 保存文件
                img.save(filename)
                print(f"截图已成功保存: {os.path.abspath(filename)}")
            else:
                print("错误: 无法获取 BufferManager")
                
        except Exception as e:
            print(f"保存截图时发生未知错误: {e}")

    def close(self):
        if self.window:
            self.window.close()

# ==========================================
# 测试代码：验证固定起点和终点
# ==========================================
if __name__ == "__main__":

    # 图1
    fixed_start = [5.0, 5.0]
    fixed_goal = [90.0, 5.0]

    # # 图2
    # fixed_start = [6.0, 6.0]
    # fixed_goal = [94.0, 94.0]



    print(f"Initializing Environment with Fixed Start: {fixed_start}, Goal: {fixed_goal}")
    
    # 方式 1: 在初始化时指定
    env = ComplexPathPlanningEnv(
        render_mode="human", 
        start_pos=fixed_start, 
        target_pos=fixed_goal
    )
    
    # 方式 2 (可选): 在 reset 时通过 options 覆盖
    # obs, info = env.reset(seed=42, options={"start_pos": [15.0, 15.0]}) 
    
    obs, info = env.reset(seed=42)
    print(f"Confirmed Start: {info['agent_pos']}")
    print(f"Confirmed Goal : {info['target_pos']}")
    
    total_reward = 0
    
    for i in range(300):
        # 简单的 P 控制器引导向目标
        target_angle_rel = obs[7]
        dist = obs[6]
        
        # 简单的避障逻辑 + 目标引导
        w = 2.0 * target_angle_rel 
        v = 1.0 
        
        # 如果前方有障碍物 (激光雷达中间几根射线距离近)，强制转向
        lidar_front = obs[8:12] # 取中间几根
        if np.min(lidar_front) < 5.0:
            v = 0.2
            w = 1.0 # 旋转避障
            
        action = np.array([v, w])
        
        obs, reward, terminated, truncated, info = env.step(action)
        total_reward += reward

        time.sleep(0.5)
        
        env.render()
        
        if terminated:
            status = "Reached Goal" if reward > 0 else "Collision"
            print(f"Episode End: {status} at step {i}")
            break
            
    print(f"Total Reward: {total_reward:.2f}")
    env.close()

