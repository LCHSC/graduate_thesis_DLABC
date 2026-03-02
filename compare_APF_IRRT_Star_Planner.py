# # # """
# # # APF-IRRT*-HS 算法实现
# # # 基于论文: "Enhanced RRT* with APF and Halton Sequence for Robot Path Planning"
# # # 作者: Mohammed T. Hameed et al.
# # # """

# # # import numpy as np
# # # import math
# # # from scipy.spatial import KDTree
# # # from typing import List, Tuple, Optional

# # # class Node:
# # #     """RRT*树节点"""
# # #     def __init__(self, pos: np.ndarray):
# # #         self.pos = pos          # 节点位置 [x, y]
# # #         self.parent = None      # 父节点
# # #         self.cost = 0.0         # 从起点到该节点的累积代价
        
# # # class APF_IRRT_HS:
# # #     """
# # #     APF-IRRT*-HS 路径规划器
    
# # #     参数说明(对应论文Table II):
# # #         k_att: 引力场增益系数 (default=10)
# # #         k_rep: 斥力场增益系数 (default=2)
# # #         d0: 障碍物影响范围 (default=10)
# # #         step_size: 扩展步长 h (default=0.45)
# # #         goal_bias_alpha: 目标偏向系数 α (default=0.4)
# # #         max_iter: 最大迭代次数 (default=80000)
# # #         neighbor_radius: rewire搜索半径 (default=2*step_size)
# # #     """
    
# # #     def __init__(self,
# # #                  k_att: float = 10.0,
# # #                  k_rep: float = 2.0,
# # #                  d0: float = 10.0,
# # #                  step_size: float = 0.45,
# # #                  goal_bias_alpha: float = 0.4,
# # #                  max_iter: int = 80000,
# # #                  neighbor_radius: float = None):
        
# # #         # APF参数
# # #         self.k_att = k_att
# # #         self.k_rep = k_rep
# # #         self.d0 = d0  # 障碍物影响距离
        
# # #         # RRT*参数
# # #         self.step_size = step_size
# # #         self.max_iter = max_iter
# # #         self.neighbor_radius = neighbor_radius if neighbor_radius else 2 * step_size
        
# # #         # 改进采样参数
# # #         self.goal_bias_alpha = goal_bias_alpha  # 论文中的系数a
        
# # #         # 内部状态
# # #         self.nodes: List[Node] = []
# # #         self.kdtree = None
        
# # #         # Halton序列缓存
# # #         self.halton_sequence = None
# # #         self.halton_index = 0
        
# # #     def plan(self, 
# # #              start: np.ndarray, 
# # #              goal: np.ndarray,
# # #              map_matrix: np.ndarray,
# # #              map_bounds: Tuple[float, float, float, float],
# # #              seed: int = 42) -> Optional[List[np.ndarray]]:
# # #         """
# # #         主规划函数
        
# # #         参数:
# # #             start: 起点坐标 [x, y]
# # #             goal: 终点坐标 [x, y]
# # #             map_matrix: 障碍物地图 (100x100), 1表示障碍物
# # #             map_bounds: 地图边界 (x_min, x_max, y_min, y_max)
# # #             seed: 随机种子(用于Halton序列生成)
            
# # #         返回:
# # #             路径点列表 [[x1,y1], [x2,y2], ...] 或 None(规划失败)
# # #         """
# # #         np.random.seed(seed)
        
# # #         # 1. 初始化
# # #         self.map_matrix = map_matrix
# # #         self.map_bounds = map_bounds
# # #         self.start = start
# # #         self.goal = goal
        
# # #         # 计算起点到终点的总距离(用于动态goal-biasing)
# # #         self.total_distance = np.linalg.norm(goal - start)
        
# # #         # 初始化树
# # #         start_node = Node(start)
# # #         self.nodes = [start_node]
        
# # #         # 预生成Halton序列(论文Algorithm 1 Line 1)
# # #         self._generate_halton_sequence(self.max_iter, map_bounds)
# # #         self.halton_index = 0
        
# # #         print(f"开始APF-IRRT*-HS规划: 起点{start}, 终点{goal}")
        
# # #         # 2. 主循环(论文Algorithm 1 Line 2-6)
# # #         for iteration in range(self.max_iter):
            
# # #             # 2.1 采样随机点(改进的goal-biasing + Halton序列)
# # #             x_rand = self._sample_point(iteration)
            
# # #             # 2.2 找到最近节点(Line 3)
# # #             x_nearest = self._nearest_node(x_rand)
            
# # #             # 2.3 结合APF进行扩展(Line 4)
# # #             x_new_pos = self._steer_with_apf(x_nearest.pos, x_rand)
            
# # #             # 2.4 碰撞检测(Line 5)
# # #             if self._check_collision_path(x_nearest.pos, x_new_pos):
# # #                 continue  # 路径碰撞,跳过
                
# # #             x_new = Node(x_new_pos)
            
# # #             # 2.5 找到邻域内的节点
# # #             near_nodes = self._find_near_nodes(x_new_pos)
            
# # #             # 2.6 选择最佳父节点(RRT*核心: choose parent)
# # #             x_new = self._choose_best_parent(x_new, near_nodes, x_nearest)
            
# # #             # 2.7 添加到树中
# # #             self.nodes.append(x_new)
            
# # #             # 2.8 重新布线(RRT*核心: rewire)
# # #             self._rewire(x_new, near_nodes)
            
# # #             # 2.9 检查是否到达目标(Line 6)
# # #             if np.linalg.norm(x_new.pos - self.goal) < self.step_size * 10:
# # #                 print(f"✓ 在第{iteration+1}次迭代找到路径")
                
# # #                 # 连接到目标
# # #                 goal_node = Node(self.goal)
# # #                 goal_node.parent = x_new
# # #                 goal_node.cost = x_new.cost + np.linalg.norm(self.goal - x_new.pos)
# # #                 self.nodes.append(goal_node)
                
# # #                 # 3. 提取路径
# # #                 path = self._extract_path(goal_node)
                
# # #                 # 4. 路径平滑(论文Algorithm 1 Line 7)
# # #                 smoothed_path = self._smooth_path(path)
                
# # #                 return smoothed_path
                
# # #             # 定期输出进度
# # #             if (iteration + 1) % 5000 == 0:
# # #                 print(f"  迭代 {iteration+1}/{self.max_iter}, 树节点数: {len(self.nodes)}")
        
# # #         print("✗ 达到最大迭代次数,未找到路径")
# # #         return None
    
# # #     def _generate_halton_sequence(self, n: int, bounds: Tuple[float, float, float, float]):
# # #         """
# # #         生成Halton序列(论文Algorithm 1 Line 1)
        
# # #         Halton序列是低差异序列,能提供比伪随机更均匀的空间覆盖
# # #         论文公式(5)(6): H_b(n) = Σ a_i(n) * b^(-i-1)
        
# # #         这里使用base=2和base=3生成二维序列
# # #         """
# # #         x_min, x_max, y_min, y_max = bounds
        
# # #         def halton_1d(index, base):
# # #             """一维Halton序列生成"""
# # #             result = 0.0
# # #             f = 1.0 / base
# # #             i = index
# # #             while i > 0:
# # #                 result += f * (i % base)
# # #                 i = i // base
# # #                 f = f / base
# # #             return result
        
# # #         # 生成[0,1]范围内的Halton点
# # #         halton_x = np.array([halton_1d(i, 2) for i in range(1, n+1)])
# # #         halton_y = np.array([halton_1d(i, 3) for i in range(1, n+1)])
        
# # #         # 缩放到地图范围
# # #         self.halton_sequence = np.column_stack([
# # #             x_min + halton_x * (x_max - x_min),
# # #             y_min + halton_y * (y_max - y_min)
# # #         ])
        
# # #     def _sample_point(self, iteration: int) -> np.ndarray:
# # #         """
# # #         改进的采样策略(论文Algorithm 1 Line 2 + 公式14)
        
# # #         关键改进:动态goal-biasing
# # #         - 当前点离目标越近,越倾向于直接采样目标点
# # #         - 当前点离目标越远,越倾向于从Halton序列采样
        
# # #         论文公式(14): P = α * (1 - D_current / D_total)
# # #         其中:
# # #             α: goal_bias_alpha (控制目标偏向强度)
# # #             D_current: 当前树最新节点到目标的距离
# # #             D_total: 起点到目标的总距离
# # #         """
# # #         # 获取当前树的最新节点(最接近目标的节点)
# # #         current_node = self.nodes[-1]
# # #         d_current = np.linalg.norm(self.goal - current_node.pos)
        
# # #         # 计算动态偏向概率(论文公式14)
# # #         bias_prob = self.goal_bias_alpha * (1 - d_current / self.total_distance)
# # #         bias_prob = np.clip(bias_prob, 0.0, 0.9)  # 限制在合理范围
        
# # #         # 按概率决定采样来源
# # #         if np.random.rand() < bias_prob:
# # #             # 直接采样目标点
# # #             return self.goal.copy()
# # #         else:
# # #             # 从Halton序列采样
# # #             sample = self.halton_sequence[self.halton_index % len(self.halton_sequence)]
# # #             self.halton_index += 1
# # #             return sample
    
# # #     def _nearest_node(self, pos: np.ndarray) -> Node:
# # #         """找到树中最接近pos的节点(论文Algorithm 1 Line 3)"""
# # #         min_dist = float('inf')
# # #         nearest = self.nodes[0]
        
# # #         for node in self.nodes:
# # #             dist = np.linalg.norm(node.pos - pos)
# # #             if dist < min_dist:
# # #                 min_dist = dist
# # #                 nearest = node
                
# # #         return nearest
    
# # #     def _steer_with_apf(self, x_near: np.ndarray, x_rand: np.ndarray) -> np.ndarray:
# # #         """
# # #         结合人工势场的扩展策略(论文Algorithm 1 Line 4)
        
# # #         核心思想:不是简单地沿x_near->x_rand方向扩展,
# # #         而是结合APF的引力和斥力,调整扩展方向
        
# # #         步骤:
# # #         1. 计算几何方向向量 α (from x_near to x_rand)
# # #         2. 计算APF合力方向 β (attractive + repulsive)
# # #         3. 融合方向: θ = α + β (归一化后)
# # #         4. 沿θ方向扩展step_size距离
# # #         """
# # #         # 1. 几何方向(论文Algorithm 1中的α)
# # #         direction = x_rand - x_near
# # #         dist = np.linalg.norm(direction)
        
# # #         if dist < 1e-6:
# # #             return x_near.copy()
            
# # #         direction_norm = direction / dist
        
# # #         # 2. 计算APF合力(论文Algorithm 1中的β)
# # #         # 2.1 引力(论文公式2: U_att = 0.5 * k_att * ||q - q_goal||^2)
# # #         vec_to_goal = self.goal - x_near
# # #         f_att = self.k_att * vec_to_goal  # F_att = -∇U_att = k_att * (q_goal - q)
        
# # #         # 2.2 斥力(论文公式3: U_rep考虑障碍物)
# # #         f_rep = self._compute_repulsive_force(x_near)
        
# # #         # 2.3 合力(论文公式4: F = F_att + F_rep)
# # #         f_total = f_att + f_rep
# # #         f_total_norm = np.linalg.norm(f_total)
        
# # #         # 3. 融合方向
# # #         if f_total_norm > 1e-6:
# # #             apf_direction = f_total / f_total_norm
# # #             # 加权融合(可调参数,这里取均值)
# # #             theta = direction_norm + apf_direction
# # #             theta_norm = np.linalg.norm(theta)
# # #             if theta_norm > 1e-6:
# # #                 theta = theta / theta_norm
# # #             else:
# # #                 theta = direction_norm
# # #         else:
# # #             theta = direction_norm
        
# # #         # 4. 沿融合方向扩展
# # #         x_new = x_near + theta * min(self.step_size, dist)
        
# # #         return x_new
    
# # #     def _compute_repulsive_force(self, pos: np.ndarray) -> np.ndarray:
# # #         """
# # #         计算位置pos处的斥力场(论文公式3)
        
# # #         U_rep(q) = 0.5 * k_rep * (1/ρ(q) - 1/d0)^2  if ρ(q) ≤ d0
# # #                  = 0                                 if ρ(q) > d0
        
# # #         F_rep = -∇U_rep
        
# # #         实现方法:
# # #         在pos周围采样,找到最近的障碍物距离ρ(q)
# # #         """
# # #         # 采样周围的点检测障碍物
# # #         sample_radius = self.d0
# # #         sample_angles = np.linspace(0, 2*np.pi, 16, endpoint=False)
        
# # #         min_obs_dist = float('inf')
# # #         closest_obs_dir = np.array([0.0, 0.0])
        
# # #         for angle in sample_angles:
# # #             for r in np.linspace(1, sample_radius, 5):
# # #                 check_pos = pos + r * np.array([np.cos(angle), np.sin(angle)])
                
# # #                 if self._is_in_obstacle(check_pos):
# # #                     if r < min_obs_dist:
# # #                         min_obs_dist = r
# # #                         closest_obs_dir = (pos - check_pos) / r  # 指向远离障碍物
# # #                     break
        
# # #         # 计算斥力
# # #         if min_obs_dist < self.d0 and min_obs_dist > 1e-3:
# # #             # 论文公式: F_rep方向远离障碍物,大小与距离成反比
# # #             magnitude = self.k_rep * (1.0/min_obs_dist - 1.0/self.d0) * (1.0/min_obs_dist**2)
# # #             f_rep = magnitude * closest_obs_dir
            
# # #             # 限制最大斥力(防止数值不稳定)
# # #             max_force = 50.0
# # #             if np.linalg.norm(f_rep) > max_force:
# # #                 f_rep = f_rep / np.linalg.norm(f_rep) * max_force
                
# # #             return f_rep
# # #         else:
# # #             return np.array([0.0, 0.0])
    
# # #     def _is_in_obstacle(self, pos: np.ndarray) -> bool:
# # #         """检查点是否在障碍物内"""
# # #         x, y = pos
# # #         x_min, x_max, y_min, y_max = self.map_bounds
        
# # #         # 边界检查
# # #         if x < x_min or x >= x_max or y < y_min or y >= y_max:
# # #             return True
            
# # #         # 栅格障碍物检查
# # #         ix, iy = int(x), int(y)
# # #         ix = np.clip(ix, 0, self.map_matrix.shape[0]-1)
# # #         iy = np.clip(iy, 0, self.map_matrix.shape[1]-1)
        
# # #         return self.map_matrix[ix, iy] == 1
    
# # #     def _check_collision_path(self, pos1: np.ndarray, pos2: np.ndarray) -> bool:
# # #         """检查路径是否与障碍物碰撞(论文Algorithm 1 Line 5)"""
# # #         # 步进检测
# # #         dist = np.linalg.norm(pos2 - pos1)
# # #         if dist < 1e-6:
# # #             return False
            
# # #         steps = int(dist / 0.5) + 1  # 每0.5m检测一次
        
# # #         for i in range(steps + 1):
# # #             t = i / steps
# # #             check_pos = pos1 + t * (pos2 - pos1)
            
# # #             if self._is_in_obstacle(check_pos):
# # #                 return True
                
# # #         return False
    
# # #     def _find_near_nodes(self, pos: np.ndarray) -> List[Node]:
# # #         """找到pos附近的所有节点(用于RRT* rewire)"""
# # #         near_nodes = []
# # #         for node in self.nodes:
# # #             if np.linalg.norm(node.pos - pos) < self.neighbor_radius:
# # #                 near_nodes.append(node)
# # #         return near_nodes
    
# # #     def _choose_best_parent(self, x_new: Node, near_nodes: List[Node], x_nearest: Node) -> Node:
# # #         """
# # #         选择最佳父节点(RRT*优化: choose parent)
        
# # #         不一定选择x_nearest作为父节点,而是在near_nodes中
# # #         选择能使x_new.cost最小的节点
# # #         """
# # #         # 初始化: 以x_nearest为父节点
# # #         best_parent = x_nearest
# # #         min_cost = x_nearest.cost + np.linalg.norm(x_new.pos - x_nearest.pos)
        
# # #         # 遍历邻域节点,寻找更优父节点
# # #         for node in near_nodes:
# # #             # 检查连接是否无碰撞
# # #             if self._check_collision_path(node.pos, x_new.pos):
# # #                 continue
                
# # #             # 计算通过该节点的代价
# # #             cost = node.cost + np.linalg.norm(x_new.pos - node.pos)
            
# # #             if cost < min_cost:
# # #                 best_parent = node
# # #                 min_cost = cost
        
# # #         # 设置父节点和代价
# # #         x_new.parent = best_parent
# # #         x_new.cost = min_cost
        
# # #         return x_new
    
# # #     def _rewire(self, x_new: Node, near_nodes: List[Node]):
# # #         """
# # #         重新布线(RRT*优化: rewire)
        
# # #         检查是否能通过x_new降低near_nodes中其他节点的代价
# # #         """
# # #         for node in near_nodes:
# # #             # 跳过x_new自己
# # #             if node is x_new:
# # #                 continue
                
# # #             # 检查连接是否无碰撞
# # #             if self._check_collision_path(x_new.pos, node.pos):
# # #                 continue
                
# # #             # 计算通过x_new的新代价
# # #             new_cost = x_new.cost + np.linalg.norm(node.pos - x_new.pos)
            
# # #             # 如果新路径更优,则更新
# # #             if new_cost < node.cost:
# # #                 node.parent = x_new
# # #                 node.cost = new_cost
                
# # #                 # 递归更新子节点代价(可选,但更严格)
# # #                 self._update_children_cost(node)
    
# # #     def _update_children_cost(self, parent_node: Node):
# # #         """递归更新子节点代价"""
# # #         for node in self.nodes:
# # #             if node.parent is parent_node:
# # #                 node.cost = parent_node.cost + np.linalg.norm(node.pos - parent_node.pos)
# # #                 self._update_children_cost(node)
    
# # #     def _extract_path(self, goal_node: Node) -> List[np.ndarray]:
# # #         """从目标节点回溯提取路径"""
# # #         path = []
# # #         current = goal_node
        
# # #         while current is not None:
# # #             path.append(current.pos.copy())
# # #             current = current.parent
            
# # #         path.reverse()  # 反转为从起点到终点
# # #         return path
    
# # #     def _smooth_path(self, path: List[np.ndarray]) -> List[np.ndarray]:
# # #         """
# # #         路径平滑(论文Algorithm 1 Line 7: Smoothing)
        
# # #         方法: Shortcut Smoothing
# # #         尝试连接路径中不相邻的点,如果直线连接无碰撞,则删除中间点
        
# # #         迭代多次以达到更好的平滑效果
# # #         """
# # #         if len(path) <= 2:
# # #             return path
            
# # #         smoothed = path.copy()
        
# # #         # 多次迭代平滑
# # #         for _ in range(5):  # 平滑迭代次数
# # #             i = 0
# # #             while i < len(smoothed) - 2:
# # #                 # 尝试连接 smoothed[i] 和 smoothed[i+2]
# # #                 if not self._check_collision_path(smoothed[i], smoothed[i+2]):
# # #                     # 可以直接连接,删除中间点
# # #                     smoothed.pop(i+1)
# # #                 else:
# # #                     i += 1
                    
# # #         return smoothed

# # # # ==========================================
# # # # 四、使用示例
# # # # ==========================================

# # # def example_usage():
# # #     """演示如何在实验环境中使用APF-IRRT*-HS"""
    
# # #     # 1. 导入你的环境
# # #     from certain_env_v2 import ComplexPathPlanningEnv
    
# # #     # 设定固定起点和终点 (题目要求: 10,10 -> 90,90)
# # #     start_pos = [10.0, 10.0]
# # #     target_pos = [90.0, 90.0]
    
# # #     # 2. 创建环境实例 (开启渲染)
# # #     # render_mode="human" 用于开启 Pyglet 窗口显示
# # #     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start_pos, target_pos=target_pos)
# # #     obs, info = env.reset(seed=42)
    
# # #     # 3. 提取规划所需信息
# # #     start = info['agent_pos']
# # #     goal = info['target_pos']
# # #     map_matrix = info['map_matrix']
# # #     map_bounds = (0.0, 100.0, 0.0, 100.0)  # (x_min, x_max, y_min, y_max)
    
# # #     # 4. 创建规划器实例(使用论文推荐参数)
# # #     planner = APF_IRRT_HS(
# # #         k_att=10.0,           # 论文Table II
# # #         k_rep=2.0,
# # #         d0=10.0,
# # #         step_size=0.45,
# # #         goal_bias_alpha=0.4,
# # #         max_iter=80000,
# # #         neighbor_radius=0.9    # 2 * step_size
# # #     )
    
# # #     # 5. 执行规划
# # #     path = planner.plan(
# # #         start=start,
# # #         goal=goal,
# # #         map_matrix=map_matrix,
# # #         map_bounds=map_bounds,
# # #         seed=42
# # #     )
    
# # #     # 6. 检查结果并渲染执行
# # #     if path is not None:
# # #         print(f"\n规划成功!")
# # #         print(f"路径长度: {len(path)} 个点")
        
# # #         # 计算总路径距离
# # #         path_arr = np.array(path)
# # #         total_dist = np.sum(np.linalg.norm(np.diff(path_arr, axis=0), axis=1))
# # #         print(f"总路径距离: {total_dist:.2f}m")
        
# # #         # --- 渲染画面部分 ---
# # #         print("开始沿路径运动演示...")
        
# # #         # 简单的纯跟踪控制器 (Pure Pursuit) 
# # #         # 为了演示效果，我们使用一个简单的循环来控制智能体沿着路径移动
        
# # #         for _ in range(2000): # 最大步数
# # #             # 获取当前车辆位置
# # #             current_pos = obs[:2]
# # #             current_yaw = math.atan2(obs[3], obs[2])
            
# # #             # 寻找路径上最近的目标点 (Lookahead)
# # #             lookahead_dist = 2.0
# # #             target_point = path[-1] # 默认最后一点
            
# # #             # 寻找路径上距离当前位置大于 lookahead_dist 的点
# # #             dists = np.linalg.norm(path_arr - current_pos, axis=1)
# # #             nearest_idx = np.argmin(dists)
            
# # #             found_target = False
# # #             for i in range(nearest_idx, len(path)):
# # #                 if np.linalg.norm(path_arr[i] - current_pos) > lookahead_dist:
# # #                     target_point = path_arr[i]
# # #                     found_target = True
# # #                     break
            
# # #             if not found_target:
# # #                 target_point = path[-1]

# # #             # 计算控制指令
# # #             dx = target_point[0] - current_pos[0]
# # #             dy = target_point[1] - current_pos[1]
# # #             target_yaw = math.atan2(dy, dx)
# # #             angle_diff = target_yaw - current_yaw
            
# # #             # 归一化角度
# # #             while angle_diff > np.pi: angle_diff -= 2*np.pi
# # #             while angle_diff < -np.pi: angle_diff += 2*np.pi
            
# # #             # 简单的P控制
# # #             w = 2.0 * angle_diff
# # #             v = 1.5 
            
# # #             # 靠近终点减速
# # #             dist_to_goal = np.linalg.norm(path[-1] - current_pos)
# # #             if dist_to_goal < 5.0:
# # #                 v = v * (dist_to_goal / 5.0)
# # #             if dist_to_goal < 1.0:
# # #                 v = 0.0
# # #                 w = 0.0
            
# # #             action = np.array([v, w])
            
# # #             obs, reward, terminated, truncated, info = env.step(action)
# # #             env.render()
            
# # #             if terminated:
# # #                 if reward > 0:
# # #                     print("到达终点!")
# # #                 else:
# # #                     print("碰撞!")
# # #                 break
                
# # #         env.close()
# # #         return path
# # #     else:
# # #         print("\n规划失败!")
# # #         env.close()
# # #         return None

# # # if __name__ == "__main__":
# # #     example_usage()

# # """
# # 改进版 APF-IRRT*-HS 算法实现
# # 针对问题:
# # 1. 增强目标吸引力 (k_att 增大)
# # 2. 将障碍物势场风险纳入路径代价 (Cost) 计算，使规划出的路径主动远离障碍物
# # """

# # import numpy as np
# # import math
# # from scipy.spatial import KDTree
# # from typing import List, Tuple, Optional

# # class Node:
# #     """RRT*树节点"""
# #     def __init__(self, pos: np.ndarray):
# #         self.pos = pos          # 节点位置 [x, y]
# #         self.parent = None      # 父节点
# #         self.cost = 0.0         # 从起点到该节点的累积代价 (含距离和风险)
        
# # class APF_IRRT_HS:
# #     """
# #     APF-IRRT*-HS 路径规划器 (风险感知增强版)
    
# #     参数说明:
# #         k_att: 引力场增益系数 (增大至 50.0 以增强目标导向性)
# #         k_rep: 斥力场增益系数 (保持 2.0 或适当调整)
# #         risk_weight: 路径代价计算中的风险权重 (新增，用于惩罚靠近障碍物的路径)
# #     """
    
# #     def __init__(self,
# #                  k_att: float = 50.0,      # [修改] 增大引力，由 10.0 -> 50.0
# #                  k_rep: float = 20.0,      # [修改] 增大斥力，确保靠近障碍物时有足够反作用力
# #                  d0: float = 15.0,         # [修改] 增大影响范围，提前感知障碍
# #                  step_size: float = 0.5,
# #                  goal_bias_alpha: float = 0.5, # [修改] 略微增加目标采样概率
# #                  max_iter: int = 80000,
# #                  neighbor_radius: float = None,
# #                  risk_weight: float = 5.0): # [新增] 风险权重系数
        
# #         # APF参数
# #         self.k_att = k_att
# #         self.k_rep = k_rep
# #         self.d0 = d0  
        
# #         # 路径风险参数
# #         self.risk_weight = risk_weight
        
# #         # RRT*参数
# #         self.step_size = step_size
# #         self.max_iter = max_iter
# #         self.neighbor_radius = neighbor_radius if neighbor_radius else 2.5 * step_size
        
# #         # 改进采样参数
# #         self.goal_bias_alpha = goal_bias_alpha 
        
# #         # 内部状态
# #         self.nodes: List[Node] = []
# #         self.halton_sequence = None
# #         self.halton_index = 0
        
# #     def plan(self, 
# #              start: np.ndarray, 
# #              goal: np.ndarray,
# #              map_matrix: np.ndarray,
# #              map_bounds: Tuple[float, float, float, float],
# #              seed: int = 42) -> Optional[List[np.ndarray]]:
# #         """
# #         主规划函数
# #         """
# #         np.random.seed(seed)
        
# #         # 1. 初始化
# #         self.map_matrix = map_matrix
# #         self.map_bounds = map_bounds
# #         self.start = start
# #         self.goal = goal
        
# #         self.total_distance = np.linalg.norm(goal - start)
        
# #         start_node = Node(start)
# #         self.nodes = [start_node]
        
# #         # 预生成Halton序列
# #         self._generate_halton_sequence(self.max_iter, map_bounds)
# #         self.halton_index = 0
        
# #         print(f"开始改进版 APF-IRRT*-HS 规划: 起点{start}, 终点{goal}")
# #         print(f"参数设置: k_att={self.k_att}, k_rep={self.k_rep}, risk_weight={self.risk_weight}")
        
# #         # 2. 主循环
# #         for iteration in range(self.max_iter):
            
# #             # 2.1 采样
# #             x_rand = self._sample_point(iteration)
            
# #             # 2.2 最近节点
# #             x_nearest = self._nearest_node(x_rand)
            
# #             # 2.3 APF 引导扩展 (Steer)
# #             x_new_pos = self._steer_with_apf(x_nearest.pos, x_rand)
            
# #             # 2.4 碰撞检测
# #             if self._check_collision_path(x_nearest.pos, x_new_pos):
# #                 continue
                
# #             x_new = Node(x_new_pos)
            
# #             # 2.5 寻找邻域节点
# #             near_nodes = self._find_near_nodes(x_new_pos)
            
# #             # 2.6 [关键修改] 选择最佳父节点 (考虑障碍物风险代价)
# #             x_new = self._choose_best_parent(x_new, near_nodes, x_nearest)
            
# #             # 2.7 添加到树
# #             self.nodes.append(x_new)
            
# #             # 2.8 [关键修改] 重新布线 (Rewire) (优化整体树的代价)
# #             self._rewire(x_new, near_nodes)
            
# #             # 2.9 检查到达目标
# #             if np.linalg.norm(x_new.pos - self.goal) < self.step_size * 2: # 放宽一点判定范围
# #                 print(f"✓ 在第{iteration+1}次迭代找到路径")
                
# #                 goal_node = Node(self.goal)
# #                 # 计算最后一段连接的代价
# #                 final_dist = np.linalg.norm(self.goal - x_new.pos)
# #                 # 目标点通常在障碍物外，风险极低，这里简化计算
# #                 goal_node.cost = x_new.cost + final_dist 
# #                 goal_node.parent = x_new
# #                 self.nodes.append(goal_node)
                
# #                 # 3. 提取与平滑
# #                 path = self._extract_path(goal_node)
# #                 smoothed_path = self._smooth_path(path)
                
# #                 return smoothed_path
                
# #             if (iteration + 1) % 5000 == 0:
# #                 print(f"  迭代 {iteration+1}/{self.max_iter}, 树节点数: {len(self.nodes)}")
        
# #         print("✗ 达到最大迭代次数,未找到路径")
# #         return None
    
# #     def _generate_halton_sequence(self, n: int, bounds: Tuple[float, float, float, float]):
# #         """生成Halton序列 (保持不变)"""
# #         x_min, x_max, y_min, y_max = bounds
# #         def halton_1d(index, base):
# #             result = 0.0
# #             f = 1.0 / base
# #             i = index
# #             while i > 0:
# #                 result += f * (i % base)
# #                 i = i // base
# #                 f = f / base
# #             return result
        
# #         halton_x = np.array([halton_1d(i, 2) for i in range(1, n+1)])
# #         halton_y = np.array([halton_1d(i, 3) for i in range(1, n+1)])
        
# #         self.halton_sequence = np.column_stack([
# #             x_min + halton_x * (x_max - x_min),
# #             y_min + halton_y * (y_max - y_min)
# #         ])
        
# #     def _sample_point(self, iteration: int) -> np.ndarray:
# #         """采样策略 (保持不变)"""
# #         current_node = self.nodes[-1]
# #         d_current = np.linalg.norm(self.goal - current_node.pos)
# #         bias_prob = self.goal_bias_alpha * (1 - d_current / self.total_distance)
# #         bias_prob = np.clip(bias_prob, 0.1, 0.9) # 保证至少有0.1的随机探索
        
# #         if np.random.rand() < bias_prob:
# #             return self.goal.copy()
# #         else:
# #             sample = self.halton_sequence[self.halton_index % len(self.halton_sequence)]
# #             self.halton_index += 1
# #             return sample
    
# #     def _nearest_node(self, pos: np.ndarray) -> Node:
# #         """寻找最近节点 (保持不变)"""
# #         min_dist = float('inf')
# #         nearest = self.nodes[0]
# #         for node in self.nodes:
# #             dist = np.linalg.norm(node.pos - pos)
# #             if dist < min_dist:
# #                 min_dist = dist
# #                 nearest = node
# #         return nearest
    
# #     # =================================================================
# #     # [核心修改模块] 势场计算与 Cost 优化
# #     # =================================================================

# #     def _get_min_obstacle_dist(self, pos: np.ndarray) -> Tuple[float, np.ndarray]:
# #         """
# #         [辅助函数] 计算当前点到最近障碍物的距离和方向
# #         返回: (距离, 指向障碍物的向量)
# #         """
# #         sample_angles = np.linspace(0, 2*np.pi, 16, endpoint=False) # 16个方向采样
# #         min_dist = float('inf')
# #         obs_vec = np.array([0.0, 0.0])
        
# #         found = False
# #         # 从近到远检测，一旦碰到障碍物即停止，提高效率
# #         check_radii = np.linspace(0.5, self.d0, 10) 
        
# #         for angle in sample_angles:
# #             dir_vec = np.array([np.cos(angle), np.sin(angle)])
# #             for r in check_radii:
# #                 # 如果这个半径已经比当前找到的最小距离还大，这个方向没必要测了(近似)
# #                 if r >= min_dist: 
# #                     break
                    
# #                 check_pos = pos + r * dir_vec
# #                 if self._is_in_obstacle(check_pos):
# #                     if r < min_dist:
# #                         min_dist = r
# #                         obs_vec = dir_vec
# #                         found = True
# #                     break # 该方向找到最近障碍，换下一个角度
        
# #         if not found:
# #             return float('inf'), np.array([0.0, 0.0])
        
# #         return min_dist, obs_vec

# #     def _compute_repulsive_force(self, pos: np.ndarray) -> np.ndarray:
# #         """计算斥力 (基于采样)"""
# #         min_dist, obs_dir = self._get_min_obstacle_dist(pos)
        
# #         if min_dist < self.d0:
# #             # F_rep = k_rep * (1/rho - 1/d0) * (1/rho^2) * (-grad_rho)
# #             # obs_dir 是从 pos 指向 obstacle 的，所以斥力方向是 -obs_dir
# #             magnitude = self.k_rep * (1.0/min_dist - 1.0/self.d0) * (1.0/min_dist**2)
# #             f_rep = -magnitude * obs_dir # 远离障碍物
            
# #             # 限制最大斥力，防止数值爆炸
# #             max_force = 100.0
# #             if np.linalg.norm(f_rep) > max_force:
# #                 f_rep = f_rep / np.linalg.norm(f_rep) * max_force
# #             return f_rep
        
# #         return np.array([0.0, 0.0])

# #     def _calculate_potential_cost(self, pos: np.ndarray) -> float:
# #         """
# #         [新增] 计算该位置的势场风险值 (Potential U_rep)
# #         用于 Cost 计算，而非受力计算。
# #         U_rep = 0.5 * k_rep * (1/rho - 1/d0)^2
# #         """
# #         min_dist, _ = self._get_min_obstacle_dist(pos)
        
# #         if min_dist < self.d0:
# #             # 使用简单的势能公式
# #             potential = 0.5 * self.k_rep * (1.0/min_dist - 1.0/self.d0)**2
# #             return potential
# #         return 0.0

# #     def _calculate_edge_cost(self, node_from: Node, pos_to: np.ndarray) -> float:
# #         """
# #         [新增] 计算两点之间的加权代价
# #         Cost = Distance * (1 + Risk_Weight * Avg_Potential)
# #         """
# #         dist = np.linalg.norm(pos_to - node_from.pos)
        
# #         # 计算终点的风险 (简化起见，只算终点，也可以算中点)
# #         risk_to = self._calculate_potential_cost(pos_to)
        
# #         # 综合代价：基本距离 + 风险惩罚
# #         # 风险越高，单位距离的代价越大，算法就会倾向于绕开
# #         weighted_cost = dist * (1.0 + self.risk_weight * risk_to)
        
# #         return weighted_cost

# #     def _steer_with_apf(self, x_near: np.ndarray, x_rand: np.ndarray) -> np.ndarray:
# #         """APF 扩展策略"""
# #         direction = x_rand - x_near
# #         dist = np.linalg.norm(direction)
        
# #         if dist < 1e-6: return x_near.copy()
        
# #         direction_norm = direction / dist
        
# #         # 1. 引力: 强力指向目标
# #         vec_to_goal = self.goal - x_near
# #         dist_to_goal = np.linalg.norm(vec_to_goal)
# #         f_att = self.k_att * (vec_to_goal / dist_to_goal) # 单位化引力方向，避免过远时引力过大
        
# #         # 2. 斥力
# #         f_rep = self._compute_repulsive_force(x_near)
        
# #         # 3. 合力
# #         f_total = f_att + f_rep
        
# #         # 4. 融合 RRT 随机方向 (Alpha) 和 APF 力 (Beta)
# #         # 这里的策略是：APF主要负责避障和导向，RRT方向负责随机探索
# #         # 我们给予 f_total 较高权重
        
# #         if np.linalg.norm(f_total) > 1e-6:
# #             apf_dir = f_total / np.linalg.norm(f_total)
# #             # 融合： 0.4 * RRT方向 + 0.6 * APF方向
# #             final_dir = 0.4 * direction_norm + 0.6 * apf_dir
# #             final_dir = final_dir / np.linalg.norm(final_dir)
# #         else:
# #             final_dir = direction_norm
            
# #         x_new = x_near + final_dir * min(self.step_size, dist)
# #         return x_new

# #     # =================================================================

# #     def _is_in_obstacle(self, pos: np.ndarray) -> bool:
# #         """障碍物检查 (保持不变)"""
# #         x, y = pos
# #         x_min, x_max, y_min, y_max = self.map_bounds
# #         if x < x_min or x >= x_max or y < y_min or y >= y_max:
# #             return True
# #         ix, iy = int(x), int(y)
# #         ix = np.clip(ix, 0, self.map_matrix.shape[0]-1)
# #         iy = np.clip(iy, 0, self.map_matrix.shape[1]-1)
# #         return self.map_matrix[ix, iy] == 1
    
# #     def _check_collision_path(self, pos1: np.ndarray, pos2: np.ndarray) -> bool:
# #         """路径碰撞检查"""
# #         dist = np.linalg.norm(pos2 - pos1)
# #         if dist < 1e-6: return False
# #         steps = int(dist / 0.5) + 1
# #         for i in range(steps + 1):
# #             t = i / steps
# #             check_pos = pos1 + t * (pos2 - pos1)
# #             if self._is_in_obstacle(check_pos):
# #                 return True
# #         return False
    
# #     def _find_near_nodes(self, pos: np.ndarray) -> List[Node]:
# #         """寻找邻域节点 (保持不变)"""
# #         near_nodes = []
# #         for node in self.nodes:
# #             if np.linalg.norm(node.pos - pos) < self.neighbor_radius:
# #                 near_nodes.append(node)
# #         return near_nodes
    
# #     def _choose_best_parent(self, x_new: Node, near_nodes: List[Node], x_nearest: Node) -> Node:
# #         """
# #         [修改] 选择最佳父节点
# #         现在使用 _calculate_edge_cost 来包含障碍物风险
# #         """
# #         # 初始化
# #         best_parent = x_nearest
# #         # 计算初始代价 (包含风险)
# #         edge_cost = self._calculate_edge_cost(x_nearest, x_new.pos)
# #         min_cost = x_nearest.cost + edge_cost
        
# #         for node in near_nodes:
# #             if self._check_collision_path(node.pos, x_new.pos):
# #                 continue
            
# #             # 计算尝试连接的代价
# #             curr_edge_cost = self._calculate_edge_cost(node, x_new.pos)
# #             cost = node.cost + curr_edge_cost
            
# #             if cost < min_cost:
# #                 best_parent = node
# #                 min_cost = cost
        
# #         x_new.parent = best_parent
# #         x_new.cost = min_cost
# #         return x_new
    
# #     def _rewire(self, x_new: Node, near_nodes: List[Node]):
# #         """
# #         [修改] 重新布线
# #         同样使用 _calculate_edge_cost 确保优化方向是远离障碍物的
# #         """
# #         for node in near_nodes:
# #             if node is x_new: continue
            
# #             if self._check_collision_path(x_new.pos, node.pos):
# #                 continue
            
# #             # 计算通过 x_new 到达 node 的新代价
# #             edge_cost = self._calculate_edge_cost(x_new, node.pos)
# #             new_cost = x_new.cost + edge_cost
            
# #             if new_cost < node.cost:
# #                 node.parent = x_new
# #                 node.cost = new_cost
# #                 self._update_children_cost(node)
    
# #     def _update_children_cost(self, parent_node: Node):
# #         """递归更新子节点代价"""
# #         for node in self.nodes:
# #             if node.parent is parent_node:
# #                 edge_cost = self._calculate_edge_cost(parent_node, node.pos)
# #                 node.cost = parent_node.cost + edge_cost
# #                 self._update_children_cost(node)
    
# #     def _extract_path(self, goal_node: Node) -> List[np.ndarray]:
# #         """提取路径 (保持不变)"""
# #         path = []
# #         current = goal_node
# #         while current is not None:
# #             path.append(current.pos.copy())
# #             current = current.parent
# #         path.reverse()
# #         return path
    
# #     def _smooth_path(self, path: List[np.ndarray]) -> List[np.ndarray]:
# #         """路径平滑 (保持不变)"""
# #         if len(path) <= 2: return path
# #         smoothed = path.copy()
# #         for _ in range(5):
# #             i = 0
# #             while i < len(smoothed) - 2:
# #                 if not self._check_collision_path(smoothed[i], smoothed[i+2]):
# #                     smoothed.pop(i+1)
# #                 else:
# #                     i += 1
# #         return smoothed

# # # ==========================================
# # # 使用示例
# # # ==========================================

# # def example_usage():
# #     """演示如何在实验环境中使用APF-IRRT*-HS"""
# #     from certain_env_v2 import ComplexPathPlanningEnv
    
# #     start_pos = [10.0, 10.0]
# #     target_pos = [90.0, 90.0]
    
# #     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start_pos, target_pos=target_pos)
# #     obs, info = env.reset(seed=42)
    
# #     start = info['agent_pos']
# #     goal = info['target_pos']
# #     map_matrix = info['map_matrix']
# #     map_bounds = (0.0, 100.0, 0.0, 100.0)
    
# #     # 创建改进后的规划器
# #     planner = APF_IRRT_HS(
# #         k_att=50.0,           # [增强] 强引力
# #         k_rep=30.0,           # [增强] 强斥力
# #         risk_weight=10.0,     # [新增] 强风险惩罚，迫使路径走中间
# #         d0=15.0,              # 感知范围
# #         step_size=0.5,
# #         max_iter=10000
# #     )
    
# #     path = planner.plan(start=start, goal=goal, map_matrix=map_matrix, map_bounds=map_bounds, seed=42)
    
# #     if path is not None:
# #         if hasattr(env, 'set_planned_path'):
# #             env.set_planned_path(np.array(path))
            
# #         print(f"\n规划成功! 路径长度: {len(path)}")
# #         path_arr = np.array(path)
# #         total_dist = np.sum(np.linalg.norm(np.diff(path_arr, axis=0), axis=1))
# #         print(f"总物理距离: {total_dist:.2f}m")
        
# #         # # 仿真执行 loop...
# #         # for _ in range(2000):
# #         #     current_pos = obs[:2]
# #         #     current_yaw = math.atan2(obs[3], obs[2])
            
# #         #     # Pure Pursuit Logic
# #         #     lookahead_dist = 2.0
# #         #     dists = np.linalg.norm(path_arr - current_pos, axis=1)
# #         #     nearest_idx = np.argmin(dists)
# #         #     target_point = path[-1]
# #         #     for i in range(nearest_idx, len(path)):
# #         #         if np.linalg.norm(path_arr[i] - current_pos) > lookahead_dist:
# #         #             target_point = path_arr[i]
# #         #             break
            
# #         #     dx = target_point[0] - current_pos[0]
# #         #     dy = target_point[1] - current_pos[1]
# #         #     target_yaw = math.atan2(dy, dx)
# #         #     angle_diff = target_yaw - current_yaw
# #         #     while angle_diff > np.pi: angle_diff -= 2*np.pi
# #         #     while angle_diff < -np.pi: angle_diff += 2*np.pi
            
# #         #     w = 2.0 * angle_diff
# #         #     v = 1.5
# #         #     if np.linalg.norm(path[-1] - current_pos) < 5.0: v *= 0.5
# #         #     if np.linalg.norm(path[-1] - current_pos) < 1.0: v = 0.0; w = 0.0
            
# #         #     obs, reward, terminated, truncated, info = env.step(np.array([v, w]))
# #         #     env.render()
# #         for step_i in range(2000): # 最大步数
# #             # 1. 获取车辆状态
# #             current_pos = obs[:2]
# #             current_yaw = math.atan2(obs[3], obs[2])
            
# #             # 2. 寻找路径上最近的点 (Nearest Point)
# #             dists = np.linalg.norm(path_arr - current_pos, axis=1)
# #             nearest_idx = np.argmin(dists)
            
# #             # 3. 寻找前瞻点 (Lookahead Point)
# #             # 策略：从最近点开始往后找，找到第一个距离大于 lookahead_dist 的点
# #             lookahead_dist = 2.0  # 前瞻距离
# #             target_point = path_arr[-1] # 默认终点
            
# #             found_target = False
# #             for i in range(nearest_idx, len(path_arr)):
# #                 if np.linalg.norm(path_arr[i] - current_pos) > lookahead_dist:
# #                     target_point = path_arr[i]
# #                     found_target = True
# #                     break
            
# #             # 4. 计算目标向量 (局部坐标系)
# #             dx = target_point[0] - current_pos[0]
# #             dy = target_point[1] - current_pos[1]
            
# #             # 将目标转换到车身局部坐标系 (Local Frame)
# #             # local_x: 车头前方为正; local_y: 车身左侧为正
# #             local_x = dx * math.cos(current_yaw) + dy * math.sin(current_yaw)
# #             local_y = -dx * math.sin(current_yaw) + dy * math.cos(current_yaw)
            
# #             # 5. [核心修复] 双向控制决策
# #             # 如果目标在车身前方 (local_x > 0) -> 前进
# #             # 如果目标在车身方 (local_x < 0) -> 倒车
            
# #             if local_x >= 0:
# #                 # === 前进模式 ===
# #                 # Pure Pursuit Curvature Formula: k = 2y / L^2
# #                 curvature = 2.0 * local_y / (lookahead_dist**2 + 1e-6)
# #                 v = 1.5
# #                 w = curvature * v * 1.5 # 乘系数增加转向灵敏度
# #             else:
# #                 # === 倒车模式 ===
# #                 # 倒车时，方向盘逻辑是反的 (就像你开真车倒车一样)
# #                 # 我们希望车尾去追目标，相当于车头远离目标
# #                 curvature = 2.0 * (-local_y) / (lookahead_dist**2 + 1e-6)
# #                 v = -1.0 # 负速度
# #                 w = -curvature * abs(v) * 1.5 # 反向打轮
            
# #             # 6. 接近终点时的特殊处理
# #             dist_to_goal = np.linalg.norm(path_arr[-1] - current_pos)
# #             if dist_to_goal < 3.0:
# #                 v = v * (dist_to_goal / 3.0) # 线性减速
# #                 if abs(v) < 0.2: v = 0.2 * np.sign(v) # 保持最小蠕动速度
            
# #             if dist_to_goal < 1.0: # 到达判定
# #                 print("到达终点!")
# #                 if hasattr(env, 'save_render'): env.save_render("success_finish.png")
# #                 break
            
# #             # 7. 发送动作
# #             action = np.array([v, w])Fren
# #             obs, reward, terminated, truncated, info = env.step(action)
# #             env.render()
            
# #             if terminated and reward > 0:
# #                 print("到达终点!")
# #                 env.save_render("apf_rrt_result.png")
# #                 break
        
# #         env.close()
# #         return path
# #     else:
# #         print("\n规划失败!")
# #         env.close()
# #         return None

# # if __name__ == "__main__":
# #     example_usage()


# """
# APF-IRRT*-HS 路径规划器 (集成 DLABC 稳定控制器版)

# 改进点:
# 1. 移植了 DLABC 的 get_action 控制器，包含原地转向(Pivot Turn)逻辑，彻底解决原地打转。
# 2. 增加了 _densify_path 方法，将 RRT* 的稀疏路径点加密为高分辨率轨迹，适配控制器。
# 3. 保持了 APF-RRT* 的避障规划能力。
# """

# import numpy as np
# import math
# from scipy.spatial import KDTree
# from typing import List, Tuple, Optional

# class Node:
#     """RRT*树节点"""
#     def __init__(self, pos: np.ndarray):
#         self.pos = pos
#         self.parent = None
#         self.cost = 0.0
        
# class APF_IRRT_HS:
#     def __init__(self,
#                  k_att: float = 50.0,
#                  k_rep: float = 20.0,
#                  d0: float = 15.0,
#                  step_size: float = 1.0, # 步长
#                  goal_bias_alpha: float = 0.5,
#                  max_iter: int = 5000,
#                  neighbor_radius: float = None,
#                  risk_weight: float = 10.0,
#                  safe_margin: float = 2.5):
        
#         self.k_att = k_att
#         self.k_rep = k_rep
#         self.d0 = d0  
#         self.risk_weight = risk_weight
#         self.safe_margin = safe_margin 
        
#         self.step_size = step_size
#         self.max_iter = max_iter
#         self.neighbor_radius = neighbor_radius if neighbor_radius else 2.5 * step_size
#         self.goal_bias_alpha = goal_bias_alpha 
        
#         self.nodes: List[Node] = []
#         self.halton_sequence = None
#         self.halton_index = 0
        
#         # [新增] 存储最终规划出的高分辨率路径
#         self.planned_path = None

#     def plan(self, start: np.ndarray, goal: np.ndarray, map_matrix: np.ndarray, 
#              map_bounds: Tuple[float, float, float, float], seed: int = 42) -> Optional[np.ndarray]:
#         """主规划函数"""
#         np.random.seed(seed)
#         self.map_matrix = map_matrix
#         self.map_bounds = map_bounds
#         self.start = start
#         self.goal = goal
#         self.total_distance = np.linalg.norm(goal - start)
        
#         start_node = Node(start)
#         self.nodes = [start_node]
#         self._generate_halton_sequence(self.max_iter, map_bounds)
#         self.halton_index = 0
        
#         print(f"APF-IRRT* 规划开始... (Safe Margin: {self.safe_margin})")
        
#         for iteration in range(self.max_iter):
#             x_rand = self._sample_point(iteration)
#             x_nearest = self._nearest_node(x_rand)
#             x_new_pos = self._steer_with_apf(x_nearest.pos, x_rand)
            
#             if self._check_collision_path(x_nearest.pos, x_new_pos):
#                 continue
                
#             x_new = Node(x_new_pos)
#             near_nodes = self._find_near_nodes(x_new_pos)
#             x_new = self._choose_best_parent(x_new, near_nodes, x_nearest)
#             self.nodes.append(x_new)
#             self._rewire(x_new, near_nodes)
            
#             # 检查是否到达目标
#             if np.linalg.norm(x_new.pos - self.goal) < self.step_size * 2:
#                 print(f"✓ 路径找到 (Iter {iteration})")
                
#                 goal_node = Node(self.goal)
#                 goal_node.parent = x_new
#                 goal_node.cost = x_new.cost + np.linalg.norm(self.goal - x_new.pos)
#                 self.nodes.append(goal_node)
                
#                 # 提取 -> 平滑 -> 加密
#                 raw_path = self._extract_path(goal_node)
#                 smoothed_path = self._smooth_path(raw_path)
                
#                 # [关键步骤] 将稀疏的关键点路径加密为密集点阵，供控制器使用
#                 self.planned_path = self._densify_path(smoothed_path, step=0.2)
                
#                 return self.planned_path
                
#         print("✗ 未找到路径")
#         return None

#     # ==========================================
#     # [新增] 移植自 DLABC 的控制器逻辑
#     # ==========================================
#     def get_action(self, obs):
#         """
#         基于 Pure Pursuit + Pivot Turn 的路径跟踪控制器
#         (直接复用 DLABC_PathPlanner 的逻辑)
#         """
#         if self.planned_path is None:
#             return np.array([0.0, 0.0])
            
#         current_pos = obs[0:2]
#         current_yaw = math.atan2(obs[3], obs[2])
        
#         # 1. 计算与终点的距离
#         dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
#         # [死区逻辑] 到达终点 2.0m 内强制停车
#         if dist_to_goal < 2.0:
#             return np.array([0.0, 0.0])

#         # 2. 目标点选择 (Lookahead)
#         # 在密集路径点中找到最近的点索引
#         dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
#         min_idx = np.argmin(dists)
        
#         # [终点锁定] 如果距离终点小于 5.0 米，强制锁定最后一个点为目标
#         if dist_to_goal < 5.0:
#             target_pt = self.planned_path[-1]
#         else:
#             # 正常巡航前瞻逻辑
#             lookahead_dist = 3.5
#             target_idx = min_idx
#             for i in range(min_idx, len(self.planned_path)):
#                 if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
#                     target_idx = i
#                     break
#             target_pt = self.planned_path[target_idx]
        
#         # 3. 计算角度误差
#         angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
#         alpha = angle_to_target - current_yaw
#         # 归一化角度到 [-pi, pi]
#         alpha = (alpha + np.pi) % (2 * np.pi) - np.pi 
        
#         # 4. 控制逻辑 (含 Pivot Turn)
#         pivot_threshold = np.radians(45) # 45度阈值
        
#         # [原地转向逻辑] 角度误差大且离终点远时，停车只转弯
#         if abs(alpha) > pivot_threshold and dist_to_goal > 3.0:
#             v = 0.0 
#             w = np.clip(2.0 * alpha, -1.0, 1.0) # 快速旋转对齐
#         else:
#             # 正常行驶
#             kp_w = 2.5
#             w = kp_w * alpha
            
#             # 速度根据角度动态调整 (转弯减速)
#             v_max = 1.5
#             v = v_max * (1.0 - abs(alpha) / pivot_threshold)
            
#             # 进近时的最小速度保证
#             if dist_to_goal < 8.0:
#                 v *= (dist_to_goal / 8.0)
#                 v = max(v, 0.2) # 最小蠕动速度
            
#             v = np.clip(v, 0.0, 2.0)
#             w = np.clip(w, -1.0, 1.0)
            
#         return np.array([v, w])

#     def _densify_path(self, path: List[np.ndarray], step: float = 0.2) -> np.ndarray:
#         """
#         [新增] 路径加密：在稀疏的关键点之间进行线性插值
#         使路径变成高分辨率的点阵，防止 Pure Pursuit 因为点太少而失效。
#         """
#         if len(path) < 2: return np.array(path)
        
#         dense_path = []
#         for i in range(len(path) - 1):
#             p1 = path[i]
#             p2 = path[i+1]
#             dist = np.linalg.norm(p2 - p1)
#             num_segments = int(dist / step)
            
#             for j in range(num_segments):
#                 # 线性插值
#                 pt = p1 + (p2 - p1) * (j / num_segments)
#                 dense_path.append(pt)
        
#         dense_path.append(path[-1]) # 加上终点
#         return np.array(dense_path)

#     # --- 以下为原有的辅助函数 (保持不变) ---
    
#     def _generate_halton_sequence(self, n, bounds):
#         x_min, x_max, y_min, y_max = bounds
#         def halton(i, b):
#             f, r = 1, 0
#             while i > 0:
#                 f /= b
#                 r += f * (i % b)
#                 i //= b
#             return r
#         hx = [x_min + (x_max-x_min) * halton(i, 2) for i in range(1, n+1)]
#         hy = [y_min + (y_max-y_min) * halton(i, 3) for i in range(1, n+1)]
#         self.halton_sequence = np.column_stack([hx, hy])

#     def _sample_point(self, iteration):
#         current_node = self.nodes[-1]
#         d_current = np.linalg.norm(self.goal - current_node.pos)
#         bias = self.goal_bias_alpha * (1 - d_current / self.total_distance)
#         if np.random.rand() < max(0.1, bias):
#             return self.goal.copy()
#         idx = self.halton_index % len(self.halton_sequence)
#         self.halton_index += 1
#         return self.halton_sequence[idx]

#     def _nearest_node(self, pos):
#         return min(self.nodes, key=lambda n: np.linalg.norm(n.pos - pos))

#     def _find_near_nodes(self, pos):
#         near_nodes = []
#         for node in self.nodes:
#             if np.linalg.norm(node.pos - pos) < self.neighbor_radius:
#                 near_nodes.append(node)
#         return near_nodes

#     def _get_min_obstacle_dist(self, pos):
#         check_r = self.d0
#         x, y = int(pos[0]), int(pos[1])
#         h, w = self.map_matrix.shape
#         r_idx = int(check_r) + 2
#         x_min, x_max = max(0, x - r_idx), min(h, x + r_idx)
#         y_min, y_max = max(0, y - r_idx), min(w, y + r_idx)
        
#         sub_map = self.map_matrix[x_min:x_max, y_min:y_max]
#         obs_xs, obs_ys = np.where(sub_map == 1)
        
#         if len(obs_xs) == 0: return float('inf'), np.zeros(2)
        
#         obs_points = np.column_stack([obs_xs + x_min, obs_ys + y_min])
#         dists = np.linalg.norm(obs_points - pos, axis=1)
#         min_idx = np.argmin(dists)
#         min_dist = dists[min_idx]
#         obs_vec = obs_points[min_idx] - pos
#         if min_dist > 1e-6: obs_vec /= min_dist
#         return min_dist, obs_vec

#     def _is_in_obstacle(self, pos):
#         x, y = pos
#         x_min, x_max, y_min, y_max = self.map_bounds
#         if x < x_min + self.safe_margin or x >= x_max - self.safe_margin or \
#            y < y_min + self.safe_margin or y >= y_max - self.safe_margin:
#             return True
#         dist, _ = self._get_min_obstacle_dist(pos)
#         return dist < self.safe_margin

#     def _check_collision_path(self, pos1, pos2):
#         dist = np.linalg.norm(pos2 - pos1)
#         if dist < 1e-6: return False
#         steps = int(dist / (self.safe_margin * 0.5)) + 2
#         for i in range(steps + 1):
#             p = pos1 + (pos2 - pos1) * (i / steps)
#             if self._is_in_obstacle(p): return True
#         return False

#     def _steer_with_apf(self, from_pos, to_pos):
#         direction = to_pos - from_pos
#         dist = np.linalg.norm(direction)
#         if dist < 1e-6: return from_pos
#         dir_norm = direction / dist
        
#         f_att = self.k_att * (self.goal - from_pos) / (np.linalg.norm(self.goal - from_pos) + 1e-6)
        
#         min_dist, obs_vec = self._get_min_obstacle_dist(from_pos)
#         f_rep = np.zeros(2)
#         if min_dist < self.d0:
#             mag = self.k_rep * (1.0/min_dist - 1.0/self.d0) * (1.0/min_dist**2)
#             f_rep = -mag * obs_vec 
            
#         f_total = f_att + f_rep
        
#         if np.linalg.norm(f_rep) > 10.0:
#             final_dir = f_rep / np.linalg.norm(f_rep)
#         elif np.linalg.norm(f_total) > 1e-6:
#             final_dir = 0.3 * dir_norm + 0.7 * (f_total / np.linalg.norm(f_total))
#             final_dir /= np.linalg.norm(final_dir)
#         else:
#             final_dir = dir_norm
            
#         return from_pos + final_dir * min(self.step_size, dist)

#     def _calculate_edge_cost(self, node_from, pos_to):
#         dist = np.linalg.norm(pos_to - node_from.pos)
#         min_dist, _ = self._get_min_obstacle_dist(pos_to)
#         risk = 0
#         if min_dist < self.d0: risk = (self.d0 - min_dist) ** 2
#         return dist * (1.0 + self.risk_weight * risk)

#     def _choose_best_parent(self, x_new, near_nodes, x_nearest):
#         best_parent = x_nearest
#         min_cost = x_nearest.cost + self._calculate_edge_cost(x_nearest, x_new.pos)
        
#         for node in near_nodes:
#             if self._check_collision_path(node.pos, x_new.pos): continue
#             cost = node.cost + self._calculate_edge_cost(node, x_new.pos)
#             if cost < min_cost:
#                 best_parent = node
#                 min_cost = cost
        
#         x_new.parent = best_parent
#         x_new.cost = min_cost
#         return x_new

#     def _rewire(self, x_new, near_nodes):
#         for node in near_nodes:
#             if node == x_new: continue
#             if self._check_collision_path(x_new.pos, node.pos): continue
            
#             cost = x_new.cost + self._calculate_edge_cost(x_new, node.pos)
#             if cost < node.cost:
#                 node.parent = x_new
#                 node.cost = cost

#     def _extract_path(self, goal_node):
#         path = []
#         curr = goal_node
#         while curr:
#             path.append(curr.pos.copy())
#             curr = curr.parent
#         return path[::-1]

#     def _smooth_path(self, path):
#         if len(path) < 3: return path
#         smoothed = [path[0]]
#         current_idx = 0
#         while current_idx < len(path) - 1:
#             next_idx = len(path) - 1
#             while next_idx > current_idx + 1:
#                 if not self._check_collision_path(path[current_idx], path[next_idx]):
#                     break
#                 next_idx -= 1
#             smoothed.append(path[next_idx])
#             current_idx = next_idx
#         return smoothed

# # # ==========================================
# # # 主程序测试
# # # ==========================================
# # # ==========================================
# # # 主程序测试 (集成全套指标评估)
# # # ==========================================
# # if __name__ == "__main__":
# #     from certain_env_v2 import ComplexPathPlanningEnv
# #     import time
    
# #     # 1. 环境初始化
# #     start = [10.0, 10.0]
# #     goal = [90.0, 90.0]
# #     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
# #     obs, info = env.reset(seed=42)
    
# #     # 2. 规划器初始化
# #     # 注意：这里使用的是上一轮修正后的 APF_IRRT_HS 类
# #     planner = APF_IRRT_HS(
# #         risk_weight=50.0,   # 强避障权重
# #         safe_margin=2.5,    # 安全膨胀半径
# #         max_iter=5000,
# #         step_size=2.0
# #     )
    
# #     print("--- Algorithm Evaluation Start ---")
# #     start_time = time.time()
    
# #     # 3. 执行规划
# #     path = planner.plan(
# #         start=info['agent_pos'], 
# #         goal=info['target_pos'], 
# #         map_matrix=info['map_matrix'], 
# #         map_bounds=(0, 100, 0, 100),
# #         seed=42
# #     )
# #     plan_duration = time.time() - start_time
    
# #     # --- 指标计算准备 (规划层) ---
# #     planned_length = 0.0
# #     planned_smoothness = 0.0
    
# #     if path is not None:
# #         # 将路径传给环境用于画虚线
# #         if hasattr(env, 'set_planned_path'):
# #             env.set_planned_path(np.array(path))
            
# #         # 计算理论规划路径长度
# #         diff = np.diff(path, axis=0)
# #         planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
# #         # 计算规划路径平滑度 (累积曲率)
# #         angles = np.arctan2(diff[:, 1], diff[:, 0])
# #         angle_diffs = np.diff(angles)
# #         # 归一化角度差到 [-pi, pi]
# #         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
# #         planned_smoothness = np.sum(np.abs(angle_diffs))
        
# #         print(f"规划成功! 耗时: {plan_duration:.4f}s")
# #         print("开始跟踪路径 (使用 Pure Pursuit + Pivot Turn)...")
# #     else:
# #         print("规划失败!")
# #         # 即使失败也继续为了展示报告结构(虽然数据为空)
    
# #     # 4. 执行跟踪 (仿真层)
# #     actual_trajectory = [info['agent_pos']] # 记录实际轨迹
# #     success = False
# #     step_count = 0
# #     max_w_change = 0 # 记录最大角速度变化，评估控制平稳性
# #     last_w = 0.0
    
# #     # 仅当规划成功才执行跟踪
# #     if path is not None:
# #         for i in range(2000): # Max steps
# #             # 获取动作
# #             action = planner.get_action(obs)
            
# #             # 记录控制量的剧烈程度
# #             max_w_change = max(max_w_change, abs(action[1] - last_w))
# #             last_w = action[1]
            
# #             # 环境步进
# #             obs, reward, terminated, truncated, info = env.step(action)
# #             actual_trajectory.append(info['agent_pos'])
# #             step_count += 1
            
# #             env.render()
            
# #             if terminated:
# #                 if reward > 0:
# #                     print("到达终点!")
# #                     success = True
# #                     if hasattr(env, 'save_render'):
# #                         env.save_render("apf_irrt_success.png")
# #                 else:
# #                     print("发生碰撞!")
# #                 break
    
# #     # --- 5. 最终性能指标统计与打印 ---
# #     actual_trajectory = np.array(actual_trajectory)
# #     actual_length = 0.0
# #     if len(actual_trajectory) > 1:
# #         diff_act = np.diff(actual_trajectory, axis=0)
# #         actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
# #     tracking_err = abs(planned_length - actual_length)
    
# #     print("\n" + "="*50)
# #     print("           ALGORITHM PERFORMANCE REPORT           ")
# #     print("="*50)
# #     print(f"Method:             APF-IRRT*-HS (Risk-Aware)")
# #     print(f"Status:             {'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'}")
# #     print(f"Planning Time:      {plan_duration:.4f} s")
# #     print(f"Steps Taken:        {step_count}")
# #     print("-" * 50)
# #     print(f"Planned Length:     {planned_length:.2f} m")
# #     print(f"Actual Length:      {actual_length:.2f} m")
# #     print(f"Tracking Err (Len): {tracking_err:.2f} m")
# #     print("-" * 50)
# #     print(f"Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)")
# #     print(f"Max Control dW:     {max_w_change:.4f} rad/s^2")
# #     print("="*50 + "\n")
    
# #     env.close()

# # ==========================================
# # 主程序测试 (批量执行并记录日志)
# # ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
#     import time
#     import numpy as np
    
#     # 定义日志文件名
#     log_filename = "apf_irrt_log.md"
    
#     # 可选：如果需要在每次重新运行程序时清空旧日志，取消下面两行的注释
#     # with open(log_filename, "w", encoding="utf-8") as f:
#     #     f.write("# APF-IRRT*-HS Algorithm Experiment Logs\n\n")

#     for num in range(50):
#         # 1. 环境初始化
#         # map1
#         # start = [10.0, 10.0]
#         # goal = [90.0, 90.0]

#         # map2
#         start = [60.0, 10.0]
#         goal = [22.0, 77.0]
        
#         # 批量运行时建议关闭渲染 (render_mode=None) 以提高速度
#         # 如果需要观察动画，请将 render_mode 改为 "human"
#         env = ComplexPathPlanningEnv(render_mode=None, start_pos=start, target_pos=goal)
#         # env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
        
#         obs, info = env.reset(seed=42)
        
#         # 2. 规划器初始化
#         planner = APF_IRRT_HS(
#             risk_weight=50.0,   # 强避障权重
#             safe_margin=2.5,    # 安全膨胀半径
#             max_iter=5000,
#             step_size=2.0
#         )
        
#         print(f"--- Experiment {num + 1} Algorithm Evaluation Start ---")
#         start_time = time.time()
        
#         # 3. 执行规划
#         path = planner.plan(
#             start=info['agent_pos'], 
#             goal=info['target_pos'], 
#             map_matrix=info['map_matrix'], 
#             map_bounds=(0, 100, 0, 100),
#             seed=42
#         )
#         plan_duration = time.time() - start_time
        
#         # --- 指标计算准备 (规划层) ---
#         planned_length = 0.0
#         planned_smoothness = 0.0
        
#         if path is not None:
#             if hasattr(env, 'set_planned_path'):
#                 env.set_planned_path(np.array(path))
                
#             # 计算理论规划路径长度
#             diff = np.diff(path, axis=0)
#             planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
            
#             # 计算规划路径平滑度 (累积曲率)
#             angles = np.arctan2(diff[:, 1], diff[:, 0])
#             angle_diffs = np.diff(angles)
#             angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#             planned_smoothness = np.sum(np.abs(angle_diffs))
        
#         # 4. 执行跟踪 (仿真层)
#         actual_trajectory = [info['agent_pos']] # 记录实际轨迹
#         success = False
#         step_count = 0
#         max_w_change = 0 # 记录最大角速度变化
#         last_w = 0.0
        
#         # 仅当规划成功才执行跟踪
#         if path is not None:
#             for i in range(2000): # Max steps
#                 # 获取动作 (使用移植自 DLABC 的控制器)
#                 action = planner.get_action(obs)
                
#                 # 记录控制量的剧烈程度
#                 max_w_change = max(max_w_change, abs(action[1] - last_w))
#                 last_w = action[1]
                
#                 # 环境步进
#                 obs, reward, terminated, truncated, info = env.step(action)
#                 actual_trajectory.append(info['agent_pos'])
#                 step_count += 1
                
#                 # 如果开启了渲染模式，这里取消注释
#                 env.render()
                
#                 if terminated:
#                     if reward > 0:
#                         success = True
#                         env.save_render("apf_irrt_success.png")
#                     break
        
#         # --- 5. 最终性能指标统计 ---
#         actual_trajectory = np.array(actual_trajectory)
#         actual_length = 0.0
#         if len(actual_trajectory) > 1:
#             diff_act = np.diff(actual_trajectory, axis=0)
#             actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
        
#         tracking_err = abs(planned_length - actual_length) if path is not None else 0.0
#         status_str = 'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'
        
#         # 构建日志内容字符串
#         log_content = f"""
# ### 第 {num + 1} 次记录
# ==================================================
#            ALGORITHM PERFORMANCE REPORT           
# ==================================================
# Method:             APF-IRRT*-HS (Risk-Aware)
# Status:             {status_str}
# Planning Time:      {plan_duration:.4f} s
# Steps Taken:        {step_count}
# --------------------------------------------------
# Planned Length:     {planned_length:.2f} m
# Actual Length:      {actual_length:.2f} m
# Tracking Err (Len): {tracking_err:.2f} m
# --------------------------------------------------
# Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)
# Max Control dW:     {max_w_change:.4f} rad/s^2
# ==================================================
# """
        
#         # 打印到控制台
#         print(log_content)
        
#         # 写入到文件
#         try:
#             with open(log_filename, "a", encoding="utf-8") as f:
#                 f.write(log_content)
#         except Exception as e:
#             print(f"写入日志文件失败: {e}")
            
#         env.close()


import numpy as np
import math
import copy
import time
from scipy.interpolate import make_interp_spline
from scipy.ndimage import distance_transform_edt # 【新增】极速距离场

class Node:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.parent = None
        self.cost = 0.0

class APF_IRRT_Star_Planner:
    """
    基于 APF 与 Informed RRT* 的混合路径规划器
    [高成功率修复版]
    改进点：
    1. 引入 EDT 极速距离场加速碰撞检测。
    2. 采用 Hybrid Steering (APF 与标准 RRT 混合生长)，打破局部极小值死锁。
    3. 修复 B-样条平滑在重复点处的崩溃问题。
    """
    def __init__(self, env, step_size=2.0, max_iter=8000): # 提升迭代上限保证找到路
        self.env = env
        self.map_matrix = env.map_matrix
        self.width = env.width
        self.height = env.height
        
        self.step_size = step_size
        self.max_iter = max_iter
        self.goal_sample_rate = 0.1
        
        # 安全相关
        self.agent_radius = 1.0 
        self.safe_margin = 1.5  
        
        # APF 参数
        self.k_att = 1.0     # 引力增益
        self.k_rep = 50.0    # 斥力增益
        self.rho_0 = 4.0     # 斥力影响范围
        
        # 内部变量
        self.start = None
        self.end = None
        self.node_list = []
        self.c_best = float('inf')
        self.best_path_node = None
        self.planned_path = None
        
        # ==========================================
        # 【性能核心】预计算欧氏距离场 (EDT)
        # ==========================================
        empty_space = 1 - self.map_matrix
        self.distance_field = distance_transform_edt(empty_space)

    def plan(self, start_pos, target_pos):
        self.start = Node(start_pos[0], start_pos[1])
        self.end = Node(target_pos[0], target_pos[1])
        self.node_list = [self.start]
        self.c_best = float('inf')
        self.best_path_node = None

        print(f"Starting APF-Informed RRT* Planning from {start_pos} to {target_pos}...")
        start_time = time.time()

        for i in range(self.max_iter):
            # 1. 动态采样策略
            if self.c_best < float('inf'):
                rnd_node = self.get_random_node_informed()
            else:
                rnd_node = self.get_random_node()

            nearest_ind = self.get_nearest_node_index(self.node_list, rnd_node)
            nearest_node = self.node_list[nearest_ind]
            
            # ==========================================
            # 【破局核心】混合生长策略 (Hybrid Steering)
            # ==========================================
            # 首选 APF 生长：利用势场引导，主动避墙
            new_node = self.apf_steer(nearest_node, rnd_node, self.step_size)
            
            # 如果 APF 生长导致撞墙（陷入极小值或过度排斥），则降级回标准几何生长
            if not self.check_collision_with_clearance(nearest_node, new_node):
                new_node = self.standard_steer(nearest_node, rnd_node, self.step_size)

            # 如果混合生长后的节点合法，则加入树中
            if self.check_collision_with_clearance(nearest_node, new_node):
                # 寻找附近节点进行 RRT* 重连 (Rewire)
                r = min(15.0, 50.0 * math.sqrt((math.log(len(self.node_list) + 1)) / (len(self.node_list) + 1)))
                near_inds = self.get_near_nodes_indices(new_node, r)
                
                new_node = self.choose_parent(new_node, near_inds)
                self.node_list.append(new_node)
                self.rewire(new_node, near_inds)
                
                # 检查是否到达终点附近
                if self.calc_dist_to_goal(new_node.x, new_node.y) <= self.step_size:
                    if self.check_collision_with_clearance(new_node, self.end):
                        final_node = Node(self.end.x, self.end.y)
                        final_node.parent = new_node
                        final_node.cost = new_node.cost + math.hypot(final_node.x - new_node.x, final_node.y - new_node.y)
                        
                        if final_node.cost < self.c_best:
                            self.c_best = final_node.cost
                            self.best_path_node = final_node
                            print(f"[Iter {i}] Found path! Cost: {self.c_best:.2f}. Start Informed RRT* optimization.")

        # 回溯路径
        if self.best_path_node is None:
            print("Failed to find path within max iterations.")
            return None
            
        path = []
        node = self.best_path_node
        while node.parent is not None:
            path.append([node.x, node.y])
            node = node.parent
        path.append([self.start.x, self.start.y])
        path.reverse()
        
        # B-spline 平滑
        self.planned_path = self.smooth_path_b_spline(path)
        print(f"Planning Finished in {time.time() - start_time:.2f}s.")
        return self.planned_path

    def standard_steer(self, from_node, to_node, step_size):
        """ 标准 RRT 纯几何生长 (Fallback 专用) """
        dist = math.hypot(to_node.x - from_node.x, to_node.y - from_node.y)
        if dist <= step_size:
            new_node = Node(to_node.x, to_node.y)
        else:
            theta = math.atan2(to_node.y - from_node.y, to_node.x - from_node.x)
            new_node = Node(from_node.x + step_size * math.cos(theta), from_node.y + step_size * math.sin(theta))
        new_node.parent = from_node
        new_node.cost = from_node.cost + math.hypot(new_node.x - from_node.x, new_node.y - from_node.y)
        return new_node

    def apf_steer(self, from_node, to_node, step_size):
        """ 带有 APF 引力与斥力的引导生长 """
        # 引力：指向采样点
        F_att_x = self.k_att * (to_node.x - from_node.x)
        F_att_y = self.k_att * (to_node.y - from_node.y)
        
        # 斥力：基于距离场快速计算
        F_rep_x = 0.0
        F_rep_y = 0.0
        
        iy = int(from_node.y)
        ix = int(from_node.x)
        check_range = int(np.ceil(self.rho_0))
        
        for r in range(max(0, iy - check_range), min(self.map_matrix.shape[0], iy + check_range + 1)):
            for c in range(max(0, ix - check_range), min(self.map_matrix.shape[1], ix + check_range + 1)):
                if self.map_matrix[r, c] == 1:
                    dist = math.hypot(from_node.x - c, from_node.y - r)
                    if 1e-3 < dist < self.rho_0:
                        # 斥力大小与方向
                        F_rep_mag = self.k_rep * (1.0 / dist - 1.0 / self.rho_0) / (dist ** 2)
                        F_rep_x += F_rep_mag * (from_node.x - c) / dist
                        F_rep_y += F_rep_mag * (from_node.y - r) / dist
                        
        F_total_x = F_att_x + F_rep_x
        F_total_y = F_att_y + F_rep_y
        
        F_mag = math.hypot(F_total_x, F_total_y)
        
        if F_mag > 1e-3:
            dx = step_size * (F_total_x / F_mag)
            dy = step_size * (F_total_y / F_mag)
        else:
            # 受力平衡时随机游走
            theta = np.random.uniform(-np.pi, np.pi)
            dx = step_size * math.cos(theta)
            dy = step_size * math.sin(theta)
            
        new_node = Node(from_node.x + dx, from_node.y + dy)
        new_node.parent = from_node
        new_node.cost = from_node.cost + math.hypot(dx, dy)
        return new_node

    def check_collision_with_clearance(self, node1, node2):
        """ 【性能核心】基于 EDT 距离场的极速向量化碰撞检测 """
        dist = math.hypot(node2.x - node1.x, node2.y - node1.y)
        if dist < 1e-3: return True
        
        # 保证每 0.5 米至少采样一个点
        n_samples = max(int(dist / 0.5), 2)
        x_vals = np.linspace(node1.x, node2.x, n_samples)
        y_vals = np.linspace(node1.y, node2.y, n_samples)
        
        # 1. 检查物理越界
        if np.any(x_vals < self.safe_margin) or np.any(x_vals >= self.width - self.safe_margin) or \
           np.any(y_vals < self.safe_margin) or np.any(y_vals >= self.height - self.safe_margin):
            return False
            
        # 2. 查表检查障碍物距离 (O(1)复杂度)
        iy = np.clip(y_vals, 0, self.height - 1).astype(int)
        ix = np.clip(x_vals, 0, self.width - 1).astype(int)
        
        if np.any(self.distance_field[iy, ix] <= self.safe_margin):
            return False
            
        return True

    def smooth_path_b_spline(self, path):
        """ B-样条平滑器 """
        path = np.array(path)
        # 【修复核心】去除重合点，防止 make_interp_spline 报 "x must be strictly increasing" 错误
        diffs = np.linalg.norm(np.diff(path, axis=0), axis=1)
        valid_idx = np.insert(diffs > 1e-3, 0, True)
        path = path[valid_idx]
        
        if len(path) < 4:
            return path
            
        t = np.linspace(0, 1, len(path))
        spline = make_interp_spline(t, path, k=3)
        
        t_smooth = np.linspace(0, 1, len(path) * 5)
        path_smooth = spline(t_smooth)
        return path_smooth

    # ==========================
    # 以下为原有基础函数，保持逻辑一致
    # ==========================
    def get_random_node(self):
        if np.random.rand() > self.goal_sample_rate:
            x = np.random.uniform(self.safe_margin, self.width - self.safe_margin)
            y = np.random.uniform(self.safe_margin, self.height - self.safe_margin)
        else:
            x, y = self.end.x, self.end.y
        return Node(x, y)

    def get_random_node_informed(self):
        c_min = math.hypot(self.start.x - self.end.x, self.start.y - self.end.y)
        if self.c_best >= float('inf') or self.c_best <= c_min:
            return self.get_random_node()
            
        center = np.array([(self.start.x + self.end.x)/2.0, (self.start.y + self.end.y)/2.0])
        theta = math.atan2(self.end.y - self.start.y, self.end.x - self.start.x)
        
        r1 = self.c_best / 2.0
        r2 = math.sqrt(self.c_best**2 - c_min**2) / 2.0
        L = np.diag([r1, r2])
        
        R = np.array([[math.cos(theta), -math.sin(theta)],
                      [math.sin(theta), math.cos(theta)]])
                      
        while True:
            u = np.random.uniform(0.0, 1.0)
            v = np.random.uniform(0.0, 2 * math.pi)
            x_ball = math.sqrt(u) * math.cos(v)
            y_ball = math.sqrt(u) * math.sin(v)
            x_rand = np.array([x_ball, y_ball])
            
            x_mapped = R @ L @ x_rand + center
            if self.safe_margin <= x_mapped[0] <= self.width - self.safe_margin and \
               self.safe_margin <= x_mapped[1] <= self.height - self.safe_margin:
                return Node(x_mapped[0], x_mapped[1])

    def get_nearest_node_index(self, node_list, rnd_node):
        dists = [(node.x - rnd_node.x)**2 + (node.y - rnd_node.y)**2 for node in node_list]
        return dists.index(min(dists))
        
    def get_near_nodes_indices(self, new_node, r):
        dists = [(node.x - new_node.x)**2 + (node.y - new_node.y)**2 for node in self.node_list]
        return [ind for ind, d in enumerate(dists) if d <= r**2]

    def choose_parent(self, new_node, near_inds):
        if not near_inds:
            return new_node
            
        costs = []
        for i in near_inds:
            near_node = self.node_list[i]
            if self.check_collision_with_clearance(near_node, new_node):
                costs.append(near_node.cost + math.hypot(near_node.x - new_node.x, near_node.y - new_node.y))
            else:
                costs.append(float('inf'))
                
        min_cost = min(costs)
        if min_cost == float('inf'):
            return new_node
            
        min_ind = near_inds[costs.index(min_cost)]
        new_node.parent = self.node_list[min_ind]
        new_node.cost = min_cost
        return new_node

    def rewire(self, new_node, near_inds):
        for i in near_inds:
            near_node = self.node_list[i]
            edge_cost = math.hypot(near_node.x - new_node.x, near_node.y - new_node.y)
            if new_node.cost + edge_cost < near_node.cost:
                if self.check_collision_with_clearance(near_node, new_node):
                    near_node.parent = new_node
                    near_node.cost = new_node.cost + edge_cost
                    self.propagate_cost_to_leaves(near_node)

    def propagate_cost_to_leaves(self, parent_node):
        for node in self.node_list:
            if node.parent == parent_node:
                node.cost = parent_node.cost + math.hypot(node.x - parent_node.x, node.y - parent_node.y)
                self.propagate_cost_to_leaves(node)

    def calc_dist_to_goal(self, x, y):
        return math.hypot(x - self.end.x, y - self.end.y)

    def get_action(self, obs):
        """ 鲁棒的纯跟踪控制器 """
        if self.planned_path is None or len(self.planned_path) == 0:
            return np.array([0.0, 0.0])
            
        current_pos = obs[0:2]
        current_yaw = math.atan2(obs[3], obs[2])
        dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
        if dist_to_goal < 2.0:
            return np.array([0.0, 0.0])

        dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
        min_idx = np.argmin(dists)
        
        if dist_to_goal < 5.0:
            target_pt = self.planned_path[-1]
        else:
            base_lookahead = 3.5
            lookahead_dist = base_lookahead
            target_idx = min_idx
            for i in range(min_idx, len(self.planned_path)):
                if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
                    target_idx = i
                    break
            target_pt = self.planned_path[target_idx]
        
        angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
        alpha = angle_to_target - current_yaw
        alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
        
        pivot_threshold = np.radians(45)
        
        if abs(alpha) > pivot_threshold and dist_to_goal > 3.0:
            v = 0.0 
            w = np.clip(2.0 * alpha, -1.0, 1.0) 
        else:
            kp_w = 2.5
            w = kp_w * alpha
            v_max = 1.5
            v = v_max * (1.0 - abs(alpha) / pivot_threshold)
            if dist_to_goal < 8.0:
                v *= (dist_to_goal / 8.0)
                v = max(v, 0.2) 
            v = np.clip(v, 0.0, 2.0)
            w = np.clip(w, -1.0, 1.0)
            
        return np.array([v, w])

# ==========================================
# 测试入口 (标准单次测试带动画渲染)
# ==========================================
# ==========================================
# 测试入口：50次重复实验与日志记录
# ==========================================
if __name__ == "__main__":
    from certain_env_v2 import ComplexPathPlanningEnv
    import time
    import numpy as np
    
    # 1. 初始化日志文件：覆盖写入表头，确保每次重新运行脚本时都是全新的记录
    log_file = "apf_irrt.md"
    with open(log_file, "w", encoding="utf-8") as f:
        f.write("# APF-Informed RRT* Algorithm 50-Run Experiment Logs\n\n")

    # 设定固定的起点和终点
    # map2
    start = [22.0, 77.0]
    goal = [60.0, 10.0]

    # map3
    # start = [8.0, 8.0]
    # goal = [90.0, 90.0]


    # 2. 开始 50 次批量重复实验
    for num in range(50):
        print(f"\n>>> 正在执行第 [{num + 1}/50] 次实验...")
        
        # 初始化环境，要求保留 render_mode="human" 以实时显示物理执行动画
        env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
        
        # 初始化 APF-IRRT* 规划器 (保留较高的迭代次数以确保成功率)
        planner = APF_IRRT_Star_Planner(env, step_size=3.0, max_iter=5000)
        
        # 优先进行环境重置与初始化 (此阶段耗时不应计入算法自身的寻优时间)
        obs, info = env.reset(seed=42)
        
        # 3. 核心打点计时：严格只测量规划器计算所需的时间
        start_time = time.time()
        path = planner.plan(info['agent_pos'], info['target_pos'])
        plan_duration = time.time() - start_time
        
        # 4. 计算理论规划路径的评价指标
        if path is not None and len(path) > 1:
            # 计算相邻点之间的欧氏距离，求和得到总长度
            diff = np.diff(path, axis=0)
            planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
            
            # 计算理论规划路径的平滑度 (即轨迹相邻段夹角之和)
            angles = np.arctan2(diff[:, 1], diff[:, 0])
            angle_diffs = np.diff(angles)
            # 统一将角度偏差限制在 [-pi, pi] 之间
            angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
            planned_smoothness = np.sum(np.abs(angle_diffs))
        else:
            # 规划失败或无有效路径的兜底处理
            planned_length = 0.0
            planned_smoothness = 0.0
        
        # 5. 初始化底层纯跟踪 (Pure Pursuit) 相关的记录变量
        actual_trajectory = [info['agent_pos']]
        success = False
        collision = False
        step_count = 0
        
        max_w_change = 0.0 # 记录单步最大角速度变化率 (反映底层控制的平稳度)
        last_w = 0.0       # 记录上一步的角速度
        
        # 将规划出的路径交由环境渲染及底层控制器读取
        if path is not None and hasattr(env, 'set_planned_path'):
            env.set_planned_path(path)

        # 6. 进入物理引擎控制循环 (单次最多运行 1000 步，避免意外死锁)
        for i in range(1000): 
            # 从控制器获取线速度 v 和角速度 w
            action = planner.get_action(obs)
            
            # 动态更新最大角速度变化率 (dW)
            max_w_change = max(max_w_change, abs(action[1] - last_w))
            last_w = action[1]
            
            # 步进执行物理环境仿真
            obs, reward, terminated, truncated, info = env.step(action)
            actual_trajectory.append(info['agent_pos'])
            step_count += 1
            
            # 实时渲染动画 (在 render_mode="human" 下生效)
            env.render()
            
            if terminated:
                # 奖励大于 0 说明安全抵达目标区域
                if reward > 0: 
                    success = True
                    env.save_render("apf_irrt_result.png")
                else: 
                    collision = True
                break
                
        # 7. 计算实际底盘跟踪产生的真实行驶长度
        actual_trajectory = np.array(actual_trajectory)
        if len(actual_trajectory) > 1:
            diff_act = np.diff(actual_trajectory, axis=0)
            actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
        else:
            actual_length = 0.0
        
        # 8. 根据实验执行结果构建您所要求的日志文本格式
        status_str = 'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'
        log_content = f"""
### 第 {num + 1} 次记录
==================================================
           ALGORITHM PERFORMANCE REPORT           
==================================================
Status:             {status_str}
Planning Time:      {plan_duration:.4f} s
Steps Taken:        {step_count}
--------------------------------------------------
Planned Length:     {planned_length:.2f} m
Actual Length:      {actual_length:.2f} m
Tracking Err (Len): {abs(planned_length - actual_length):.2f} m
--------------------------------------------------
Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)
Max Control dW:     {max_w_change:.4f} rad/s^2
==================================================
"""
        
        # 在控制台打印当前轮次的测试详情
        print(log_content)
        
        # 使用追加模式 ("a") 动态将本次实验数据写入 apf_irrt.md 日志中
        try:
            with open(log_file, "a", encoding="utf-8") as f:
                f.write(log_content)
        except Exception as e:
            print(f"写入日志文件失败: {e}")
        
        # 每一轮结束时强制关闭当前环境，释放窗口资源，避免内存泄漏
        env.close()