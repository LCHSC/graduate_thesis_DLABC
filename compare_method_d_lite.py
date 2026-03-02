import numpy as np
import math
import heapq
import time
import copy

class DLitePlanner:
    """
    [Benchmark Algorithm] D* Lite Path Planner
    
    复现自论文: "Optimizing Pathfinding in Dynamic Environments: A Comparative Study of A* and D-Lite Algorithms"
    
    特性:
    1. 反向搜索: 从 Goal 向 Start 搜索，这是 D* Lite 的核心特性，便于动态重规划。
    2. 障碍物膨胀: 针对 env.agent_size=2.0 进行地图预处理，确保物理可行性。
    3. 路径平滑: 将栅格路径转换为中心点坐标，供控制器跟踪。
    """

    def __init__(self, env, safety_margin=3):
        """
        :param env: 仿真环境对象
        :param safety_margin: 膨胀半径(格)，agent_size=2.0 对应至少需要 1-2 格的缓冲
        """
        self.env = env
        self.raw_map = env.map_matrix
        self.width = env.width
        self.height = env.height
        self.safety_margin = safety_margin
        
        # 预计算膨胀后的地图 (Configuration Space)
        self.grid_map = self._inflate_map(self.raw_map, self.safety_margin)
        
        # D* Lite 核心数据结构
        self.g = {}       # g-values: 到目标的实际代价
        self.rhs = {}     # rhs-values: 一步前瞻代价
        self.U = []       # 优先队列 (Open List)
        self.km = 0       # Key modifier (用于动态环境，静态下为0)
        
        self.s_start = None
        self.s_goal = None
        self.path = None

    def _inflate_map(self, map_matrix, margin):
        """
        障碍物膨胀处理
        简单的高斯卷积或形态学膨胀逻辑，这里用简单的距离遍历实现
        """
        rows, cols = map_matrix.shape
        inflated_map = np.zeros_like(map_matrix)
        
        # 获取所有障碍物坐标
        obs_x, obs_y = np.where(map_matrix == 1)
        
        # 如果地图太大，这种暴力法会慢，但对于 100x100 足够快
        for r in range(rows):
            for c in range(cols):
                if map_matrix[r, c] == 1:
                    inflated_map[r, c] = 1
                    continue
                
                # 检查周边 margin 范围内是否有障碍物
                # 为了效率，只检查局部窗口
                r_min = max(0, r - margin)
                r_max = min(rows, r + margin + 1)
                c_min = max(0, c - margin)
                c_max = min(cols, c + margin + 1)
                
                if np.sum(map_matrix[r_min:r_max, c_min:c_max]) > 0:
                    inflated_map[r, c] = 1
                    
        return inflated_map

    def _calculate_key(self, s):
        """
        论文公式: CalculateKey(s)
        Key = [min(g(s), rhs(s)) + h(s_start, s) + km; min(g(s), rhs(s))]
        """
        min_val = min(self.g.get(s, float('inf')), self.rhs.get(s, float('inf')))
        # 启发式函数: 欧几里得距离
        h_val = np.linalg.norm(np.array(s) - np.array(self.s_start))
        return (min_val + h_val + self.km, min_val)

    def _update_vertex(self, u):
        """
        论文算法: UpdateVertex(u)
        """
        if u != self.s_goal:
            # rhs(u) = min(c(u, s') + g(s')) for all s' in neighbors
            min_rhs = float('inf')
            for s_prime in self._get_neighbors(u):
                cost = self._cost(u, s_prime) + self.g.get(s_prime, float('inf'))
                if cost < min_rhs:
                    min_rhs = cost
            self.rhs[u] = min_rhs

        # 从优先队列中移除 u (如果有)
        # Python heapq 不支持直接移除，通常通过标记失效或重新入堆处理
        # 这里简化为重新入堆，并在 pop 时检查
        
        g_u = self.g.get(u, float('inf'))
        rhs_u = self.rhs.get(u, float('inf'))

        if g_u != rhs_u:
            heapq.heappush(self.U, (self._calculate_key(u), u))

    def _compute_shortest_path(self):
        """
        论文算法: ComputeShortestPath()
        """
        while True:
            if not self.U:
                break
            
            k_old, u = self.U[0] # Peek top
            k_new = self._calculate_key(u)
            
            # 终止条件: start 节点达到一致性，且堆顶 Key 大于 start 的 Key
            start_key = self._calculate_key(self.s_start)
            if k_old >= start_key and self.rhs.get(self.s_start, float('inf')) == self.g.get(self.s_start, float('inf')):
                break
                
            heapq.heappop(self.U) # Pop
            
            if k_old < k_new:
                heapq.heappush(self.U, (k_new, u))
            elif self.g.get(u, float('inf')) > self.rhs.get(u, float('inf')):
                self.g[u] = self.rhs[u]
                for s in self._get_neighbors(u):
                    self._update_vertex(s)
            else:
                self.g[u] = float('inf')
                self._update_vertex(u) # Update u itself
                for s in self._get_neighbors(u):
                    self._update_vertex(s)

    def _get_neighbors(self, u):
        """8-邻域搜索"""
        neighbors = []
        x, y = u
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                if dx == 0 and dy == 0: continue
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    if self.grid_map[nx, ny] == 0: # 无碰撞
                        neighbors.append((nx, ny))
        return neighbors

    def _cost(self, u, v):
        """两点间代价: 欧几里得距离 (用于 Grid 移动代价)"""
        return np.linalg.norm(np.array(u) - np.array(v))

    def plan(self, start_pos, target_pos):
        """
        执行路径规划
        :param start_pos: [float, float]
        :param target_pos: [float, float]
        :return: path (numpy array)
        """
        print("D* Lite: Starting Planning...")
        
        # 1. 坐标离散化
        self.s_start = (int(start_pos[0]), int(start_pos[1]))
        self.s_goal = (int(target_pos[0]), int(target_pos[1]))
        
        # 2. 初始化
        self.U = []
        self.km = 0
        self.g = {}
        self.rhs = {}
        
        self.rhs[self.s_goal] = 0
        heapq.heappush(self.U, (self._calculate_key(self.s_goal), self.s_goal))
        
        # 3. 计算路径
        start_time = time.time()
        self._compute_shortest_path()
        duration = time.time() - start_time
        
        # 4. 提取路径 (梯度下降法从 Start 走到 Goal)
        path = [np.array(self.s_start)]
        curr = self.s_start
        
        # 安全计数防止死循环
        max_steps = self.width * self.height 
        steps = 0
        
        while curr != self.s_goal and steps < max_steps:
            min_cost = float('inf')
            next_node = None
            
            # 贪婪地找 g 值最小的邻居 (D* Lite 中 g 值代表到 Goal 的距离)
            for s_prime in self._get_neighbors(curr):
                # Cost = c(curr, s') + g(s')
                c = self._cost(curr, s_prime) + self.g.get(s_prime, float('inf'))
                if c < min_cost:
                    min_cost = c
                    next_node = s_prime
            
            if next_node is None:
                print("D* Lite: No path found!")
                return None
            
            # 添加 0.5 偏移量，使路径点位于栅格中心
            path.append(np.array([next_node[0] + 0.5, next_node[1] + 0.5]))
            curr = next_node
            steps += 1
            
        print(f"D* Lite: Path found in {duration:.4f}s with {len(path)} steps.")
        
        # 简单的路径平滑/稀疏化 (可选，减少控制抖动)
        self.path = np.array(path)
        return self.path

    def get_action(self, obs):
        """
        控制器: 纯跟踪算法 (Pure Pursuit) 适配 D* Lite 的离散路径
        """
        if self.path is None or len(self.path) < 2:
            return np.array([0.0, 0.0])
            
        current_pos = obs[0:2]
        current_yaw = math.atan2(obs[3], obs[2])
        
        # 1. 寻找最近点和前瞻点
        dists = np.linalg.norm(self.path - current_pos, axis=1)
        min_idx = np.argmin(dists)
        
        lookahead_dist = 2.5 # 前瞻距离
        target_pt = self.path[-1]
        
        # 向前搜索 Lookahead Point
        for i in range(min_idx, len(self.path)):
            if np.linalg.norm(self.path[i] - current_pos) > lookahead_dist:
                target_pt = self.path[i]
                break
        
        # 2. 终点逻辑 (防止原地打转)
        dist_to_goal = np.linalg.norm(self.path[-1] - current_pos)
        if dist_to_goal < 5.0:
            target_pt = self.path[-1] # 锁定终点
            if dist_to_goal < 1.0:    # 到达判定
                return np.array([0.0, 0.0])
        
        # 3. 计算控制量
        angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
        alpha = angle_to_target - current_yaw
        alpha = (alpha + np.pi) % (2 * np.pi) - np.pi # 归一化 [-pi, pi]
        
        # 4. 转向与速度
        kp_w = 2.0
        w = kp_w * alpha
        w = np.clip(w, -1.0, 1.0)
        
        # 智能速度: 转向时减速
        v_base = 1.5
        v = v_base * (1.0 - abs(alpha) / (np.pi / 2))
        
        # 进近减速
        if dist_to_goal < 5.0:
            v = v * (dist_to_goal / 5.0)
            v = max(v, 0.2) # 最小蠕动速度
            
        v = np.clip(v, 0.0, 2.0)
        
        return np.array([v, w])

# ==========================================
# Main Block (参考 DLABC_PathPlanner.py)
# ==========================================
if __name__ == "__main__":
    from certain_env_v2 import ComplexPathPlanningEnv
    import time
    
    # 1. 初始化环境
    # map1
    # start = [10.0, 10.0]
    # goal = [90.0, 90.0]

    # map2
    start = [22.0, 77.0]
    goal = [48.0, 20.0]

    # 注意: render_mode="human" 开启渲染窗口
    env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
    # 2. 初始化规划器 (Benchmark)
    # safety_margin=3 意味着给障碍物加 3 格宽的虚拟边界，防止擦碰
    planner = DLitePlanner(env, safety_margin=3)
    
    print("--- Benchmark Evaluation Start (D* Lite) ---")
    start_time = time.time()
    
    # 3. 重置与规划
    obs, info = env.reset(seed=42)
    path = planner.plan(info['agent_pos'], info['target_pos'])
    plan_duration = time.time() - start_time
    
    # 传给环境用于画虚线 (方便调试)
    if path is not None and hasattr(env, 'set_planned_path'):
        env.set_planned_path(path)
        
    # 计算理论指标
    if path is not None:
        diff = np.diff(path, axis=0)
        planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
    else:
        planned_length = 0.0
    
    # 4. 执行跟踪
    actual_trajectory = [info['agent_pos']]
    success = False
    step_count = 0
    
    for i in range(2000): # Max steps
        action = planner.get_action(obs)
        
        obs, reward, terminated, truncated, info = env.step(action)
        actual_trajectory.append(info['agent_pos'])
        step_count += 1
        
        env.render()
        
        if terminated:
            if reward > 0: 
                success = True
                print("Goal Reached!")
                # 保存结果截图
                if hasattr(env, 'save_render'):
                    env.save_render("dlite_benchmark_result.png")
            else:
                print("Collision!")
            break
            
    # 5. 性能指标统计
    actual_trajectory = np.array(actual_trajectory)
    diff_act = np.diff(actual_trajectory, axis=0)
    actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
    print("\n" + "="*50)
    print("           BENCHMARK PERFORMANCE REPORT           ")
    print("="*50)
    print(f"Method:             D* Lite (Grid-based)")
    print(f"Status:             {'SUCCESS' if success else 'FAILURE'}")
    print(f"Planning Time:      {plan_duration:.4f} s")
    print(f"Steps Taken:        {step_count}")
    print("-" * 50)
    print(f"Planned Length:     {planned_length:.2f} m")
    print(f"Actual Length:      {actual_length:.2f} m")
    print(f"Tracking Err (Len): {abs(planned_length - actual_length):.2f} m")
    print("="*50 + "\n")
    
    env.close()