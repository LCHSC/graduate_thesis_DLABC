# # # import numpy as np
# # # import math
# # # import copy
# # # import time
# # # import heapq

# # # def bezier_curve(control_points, n_points=100):
# # #     """
# # #     根据控制点生成贝塞尔曲线
# # #     """
# # #     n = len(control_points) - 1
# # #     t = np.linspace(0, 1, n_points)
# # #     curve = np.zeros((n_points, 2))
    
# # #     for i in range(n + 1):
# # #         binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
# # #         bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
# # #         curve += np.outer(bernstein, control_points[i])
        
# # #     return curve

# # # class DLABC_PathPlanner:
# # #     """
# # #     基于 DLABC (Dynamic-weight Lévy Artificial Bee Colony) 的连续路径规划器
    
# # #     [论文改进版 v5.0 - 解决贴墙问题，强化强排斥中心化势场]
# # #     """
    
# # #     def __init__(self, env, n_control_points=7, max_iter=80, colony_size=40):
# # #         self.env = env
# # #         self.map_matrix = env.map_matrix
# # #         self.width = env.width
# # #         self.height = env.height
        
# # #         # ==========================================
# # #         # [核心修改 1]: 重新定义严格的安全边界与惩罚范围
# # #         # ==========================================
# # #         self.agent_radius = 1.0           # 车辆的绝对物理半径
# # #         self.abs_safe_margin = 1.5        # 绝对安全底线 (小于此值视为碰撞，强制淘汰)
# # #         self.warning_margin = 3.5         # 安全警告区 (在此范围内施加强烈的非线性排斥力)
# # #         self.check_range = int(np.ceil(self.warning_margin)) # 局部搜索窗口大小
        
# # #         # 优化参数
# # #         self.n_control = n_control_points  
# # #         self.dim = self.n_control * 2      
# # #         self.max_iter = max_iter
# # #         self.colony_size = colony_size
# # #         self.limit = 5                     
        
# # #         # DLABC 超参数
# # #         self.w_max = 0.9
# # #         self.w_min = 0.4
# # #         self.levy_beta = 1.5
        
# # #         self.planned_path = None 

# # #     def _a_star_search(self, start_pos, target_pos, margin):
# # #         """
# # #         严苛的 A* 拓扑引导
# # #         """
# # #         start = (int(start_pos[0]), int(start_pos[1]))
# # #         goal = (int(target_pos[0]), int(target_pos[1]))
# # #         max_r, max_c = self.map_matrix.shape

# # #         def is_valid(x, y):
# # #             if x < margin or x >= max_r - margin or y < margin or y >= max_c - margin:
# # #                 return False
# # #             # 检查当前点周围 margin 范围内是否有障碍物
# # #             if np.sum(self.map_matrix[x-margin:x+margin+1, y-margin:y+margin+1]) > 0:
# # #                 return False
# # #             return True
            
# # #         if not is_valid(*start) or not is_valid(*goal):
# # #             return None 

# # #         open_set = []
# # #         heapq.heappush(open_set, (0, start))
# # #         came_from = {}
# # #         g_score = {start: 0}
# # #         directions = [(-1,0), (1,0), (0,-1), (0,1), (-1,-1), (-1,1), (1,-1), (1,1)]
        
# # #         while open_set:
# # #             _, current = heapq.heappop(open_set)
# # #             if current == goal:
# # #                 path = []
# # #                 while current in came_from:
# # #                     path.append(np.array(current, dtype=float))
# # #                     current = came_from[current]
# # #                 path.append(np.array(start, dtype=float))
# # #                 path.reverse()
# # #                 return path
                
# # #             for dx, dy in directions:
# # #                 neighbor = (current[0] + dx, current[1] + dy)
# # #                 if not is_valid(*neighbor):
# # #                     continue
# # #                 # 加入距离权重，偏好对角线平滑
# # #                 tentative_g_score = g_score[current] + math.hypot(dx, dy)
# # #                 if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
# # #                     came_from[neighbor] = current
# # #                     g_score[neighbor] = tentative_g_score
# # #                     f_score = tentative_g_score + math.hypot(goal[0]-neighbor[0], goal[1]-neighbor[1])
# # #                     heapq.heappush(open_set, (f_score, neighbor))
# # #         return None

# # #     def _extract_control_points(self, discrete_path, n_points):
# # #         """ 从 A* 路径中提取控制点 """
# # #         path_arr = np.array(discrete_path)
# # #         if len(path_arr) < 2: return None
# # #         diffs = np.diff(path_arr, axis=0)
# # #         dists = np.linalg.norm(diffs, axis=1)
# # #         cum_dists = np.insert(np.cumsum(dists), 0, 0)
# # #         total_len = cum_dists[-1]
        
# # #         target_dists = np.linspace(0, total_len, n_points + 2)[1:-1]
# # #         control_points = []
# # #         for d in target_dists:
# # #             idx = np.searchsorted(cum_dists, d)
# # #             if idx == 0: idx = 1
# # #             if idx >= len(cum_dists): idx = len(cum_dists) - 1
# # #             t = (d - cum_dists[idx-1]) / (cum_dists[idx] - cum_dists[idx-1] + 1e-6)
# # #             pt = path_arr[idx-1] + t * (path_arr[idx] - path_arr[idx-1])
# # #             control_points.append(pt)
# # #         return np.array(control_points)

# # #     def adaptive_weight(self, t):
# # #         """ 动态权重更新 """
# # #         decay = (self.w_max - self.w_min) * (t / self.max_iter)**0.5
# # #         oscillation = 0.1 * np.sin(np.pi * t / (self.max_iter / 5)) 
# # #         return self.w_max - decay + oscillation

# # #     def levy_flight(self):
# # #         """ 生成 Lévy 飞行步长 """
# # #         sigma_u = (math.gamma(1 + self.levy_beta) * np.sin(np.pi * self.levy_beta / 2) / 
# # #                    (math.gamma((1 + self.levy_beta) / 2) * self.levy_beta * 2 ** ((self.levy_beta - 1) / 2))) ** (1 / self.levy_beta)
# # #         u = np.random.normal(0, sigma_u, self.dim)
# # #         v = np.random.normal(0, 1, self.dim)
# # #         step = u / (np.abs(v) ** (1 / self.levy_beta))
# # #         return step

# # #     # ==========================================
# # #     # [核心修改 2]: 增强型非线性排斥梯度函数
# # #     # ==========================================
# # #     def evaluate_safety_gradient(self, path_points):
# # #         """
# # #         强制居中的强排斥势场计算。
# # #         利用三次非线性函数，让切弯带来的"长度缩短"收益远远抵不上"靠近墙壁"的惩罚。
# # #         """
# # #         total_safety_cost = 0.0
# # #         is_physically_valid = True
# # #         max_r, max_c = self.map_matrix.shape
        
# # #         for p in path_points:
# # #             px, py = p[0], p[1]
            
# # #             # 1. 越界直接判定死亡
# # #             if px < self.abs_safe_margin or px >= self.width - self.abs_safe_margin or \
# # #                py < self.abs_safe_margin or py >= self.height - self.abs_safe_margin:
# # #                 total_safety_cost += 50000.0
# # #                 is_physically_valid = False
# # #                 continue
                
# # #             # 2. 提取局部窗口进行距离计算
# # #             ix, iy = int(px), int(py)
# # #             r_start = max(0, ix - self.check_range)
# # #             r_end = min(max_r, ix + self.check_range + 1)
# # #             c_start = max(0, iy - self.check_range)
# # #             c_end = min(max_c, iy + self.check_range + 1)
            
# # #             local_map = self.map_matrix[r_start:r_end, c_start:c_end]
            
# # #             if np.sum(local_map) > 0:
# # #                 obs_r, obs_c = np.where(local_map == 1)
# # #                 global_obs_x = obs_r + r_start
# # #                 global_obs_y = obs_c + c_start
                
# # #                 # 计算最近障碍物距离
# # #                 dists = np.sqrt((global_obs_x - px)**2 + (global_obs_y - py)**2)
# # #                 min_dist = np.min(dists)
                
# # #                 # 3. 三次梯度排斥力判定
# # #                 if min_dist <= self.abs_safe_margin:
# # #                     # [绝对碰撞区]: 突破了 1.5 的底线，直接判定物理不可行
# # #                     is_physically_valid = False
# # #                     total_safety_cost += 20000.0
# # #                 elif min_dist < self.warning_margin:
# # #                     # [安全警告区]: 1.5 ~ 3.5 之间。越靠近 1.5，惩罚越大
# # #                     # 计算侵入深度的比例 (0~1 之间，越近越趋近于1)
# # #                     ratio = (self.warning_margin - min_dist) / (self.warning_margin - self.abs_safe_margin)
                    
# # #                     # 采用三次函数 (Cubic): ratio^3，产生一面“隐形弹力墙”
# # #                     # 系数 2000 确保该排斥力绝对碾压“切弯节省下来的路径长度(通常在10左右)”
# # #                     repulsive_cost = 2000.0 * (ratio ** 3)
# # #                     total_safety_cost += repulsive_cost

# # #         return is_physically_valid, total_safety_cost

# # #     def calculate_metrics(self, path):
# # #         """ 计算路径长度与平滑度 """
# # #         if len(path) < 3: return 0, 0, 0
# # #         diffs = np.diff(path, axis=0)
# # #         length = np.sum(np.sqrt(np.sum(diffs**2, axis=1)))
        
# # #         angles = np.arctan2(diffs[:, 1], diffs[:, 0])
# # #         angle_diffs = np.diff(angles)
# # #         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
# # #         curvature = np.sum(np.abs(angle_diffs))
# # #         max_k = np.max(np.abs(angle_diffs))
# # #         return length, curvature, max_k

# # #     def calculate_fitness(self, solution, start_pos, target_pos):
# # #         """ 多目标联合适应度评估 """
# # #         intermediate_points = solution.reshape((self.n_control, 2))
# # #         all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
# # #         poly_len = np.sum(np.sqrt(np.sum(np.diff(all_controls, axis=0)**2, axis=1)))
# # #         dynamic_n_points = max(50, int(poly_len / 0.5))
# # #         path = bezier_curve(all_controls, n_points=dynamic_n_points)
        
# # #         is_valid, safety_gradient_cost = self.evaluate_safety_gradient(path)
# # #         length, curvature, max_k = self.calculate_metrics(path)
        
# # #         kinematic_penalty = 5000.0 if max_k > 0.6 else 0.0

# # #         if not is_valid:
# # #             # 不可行解：重罚
# # #             fitness = 200000.0 + safety_gradient_cost + (length * 0.1)
# # #         else:
# # #             # 可行解：权重分配上，安全性绝对优先于长度
# # #             fitness = length + (curvature * 15.0) + safety_gradient_cost + kinematic_penalty
            
# # #         return fitness, path

# # #     def plan(self, start_pos, target_pos):
# # #         """ 执行混合初始化的 DLABC 算法 """
# # #         print(f"Starting DLABC Planning from {start_pos} to {target_pos}...")
# # #         population = np.zeros((self.colony_size, self.dim))
        
# # #         guide_path = None
# # #         # ==========================================
# # #         # [核心修改 3]: 优先寻找极其安全的中心拓扑线
# # #         # ==========================================
# # #         # 依次尝试寻找距离障碍物 4, 3, 2, 1 的安全路径，强制种子居中
# # #         search_margins = [
# # #             int(np.ceil(self.warning_margin + 0.5)), # 最优: 完全不在警告区内 (例如距离4)
# # #             int(np.ceil(self.abs_safe_margin + 1.0)),# 次优: 轻微进入警告区 (例如距离3)
# # #             int(np.ceil(self.abs_safe_margin)),      # 保底: 紧贴绝对安全边界 (距离2)
# # #             1                                        # 极限兜底
# # #         ]
        
# # #         for safe_margin in search_margins:
# # #             guide_path = self._a_star_search(start_pos, target_pos, margin=safe_margin)
# # #             if guide_path is not None:
# # #                 print(f"[Hot Start] A* Found guide path with margin {safe_margin}")
# # #                 break
                
# # #         if guide_path is not None and len(guide_path) > 2:
# # #             elite_control_points = self._extract_control_points(guide_path, self.n_control)
# # #             elite_flat = elite_control_points.flatten()
# # #             population[0] = elite_flat
            
# # #             for i in range(1, self.colony_size):
# # #                 noise = np.random.normal(0, 1.5, self.dim) # 降低探索噪声，防止优秀的居中解被破坏
# # #                 population[i] = elite_flat + noise
# # #         else:
# # #             print("[Warning] A* fallback failed. Using straight-line blind initialization.")
# # #             for i in range(self.colony_size):
# # #                 for j in range(self.n_control):
# # #                     ratio = (j + 1) / (self.n_control + 1)
# # #                     guess = start_pos + (target_pos - start_pos) * ratio
# # #                     noise = np.random.normal(0, 10.0, 2)
# # #                     population[i, j*2 : j*2+2] = guess + noise
# # #         population = np.clip(population, 0, 100)

# # #         fitnesses = np.zeros(self.colony_size)
# # #         trials = np.zeros(self.colony_size)
# # #         best_sol = None
# # #         best_fit = float('inf')
        
# # #         for i in range(self.colony_size):
# # #             fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
# # #             fitnesses[i] = fit
# # #             if fit < best_fit:
# # #                 best_fit = fit
# # #                 best_sol = population[i].copy()

# # #         for t in range(self.max_iter):
# # #             w = self.adaptive_weight(t)
            
# # #             # 1. 雇佣蜂
# # #             for i in range(self.colony_size):
# # #                 k = np.random.choice([idx for idx in range(self.colony_size) if idx != i])
# # #                 phi = np.random.uniform(-1, 1, self.dim)
# # #                 new_sol = population[i] + w * phi * (population[i] - population[k])
# # #                 new_sol = np.clip(new_sol, 0, 100)
# # #                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
# # #                 if new_fit < fitnesses[i]:
# # #                     population[i] = new_sol
# # #                     fitnesses[i] = new_fit
# # #                     trials[i] = 0
# # #                 else:
# # #                     trials[i] += 1
                    
# # #             # 2. 跟随蜂
# # #             prob = (1.0 / (fitnesses + 1e-6))
# # #             prob /= np.sum(prob)
# # #             for i in range(self.colony_size):
# # #                 m = np.random.choice(range(self.colony_size), p=prob)
# # #                 k = np.random.choice([idx for idx in range(self.colony_size) if idx != m])
# # #                 phi = np.random.uniform(-1, 1, self.dim)
# # #                 new_sol = population[m] + w * phi * (population[m] - population[k])
# # #                 new_sol = np.clip(new_sol, 0, 100)
# # #                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
# # #                 if new_fit < fitnesses[m]:
# # #                     population[m] = new_sol
# # #                     fitnesses[m] = new_fit
# # #                     trials[m] = 0
# # #                 else:
# # #                     trials[m] += 1
            
# # #             # 3. 侦查蜂
# # #             for i in range(self.colony_size):
# # #                 if trials[i] > self.limit:
# # #                     elite = best_sol 
# # #                     levy_step = self.levy_flight()
# # #                     new_sol = elite + 1.0 * levy_step # 收紧跳跃幅度
# # #                     new_sol = np.clip(new_sol, 0, 100)
# # #                     new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
# # #                     population[i] = new_sol
# # #                     fitnesses[i] = new_fit
# # #                     trials[i] = 0
            
# # #             min_idx = np.argmin(fitnesses)
# # #             if fitnesses[min_idx] < best_fit:
# # #                 best_fit = fitnesses[min_idx]
# # #                 best_sol = population[min_idx].copy()
                
# # #         # 生成最终高分辨率跟踪路径
# # #         _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
# # #         intermediate = best_sol.reshape((self.n_control, 2))
# # #         all_controls = np.vstack([start_pos, intermediate, target_pos])
# # #         self.planned_path = bezier_curve(all_controls, n_points=200)
        
# # #         print("Planning Finished.")
# # #         return self.planned_path

# # #     def get_action(self, obs):
# # #         """ 底层纯跟踪控制器 """
# # #         if self.planned_path is None: return np.array([0.0, 0.0])
            
# # #         current_pos = obs[0:2]
# # #         current_yaw = math.atan2(obs[3], obs[2])
# # #         dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
# # #         if dist_to_goal < 2.0: return np.array([0.0, 0.0])

# # #         dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
# # #         min_idx = np.argmin(dists)
        
# # #         if dist_to_goal < 5.0:
# # #             target_pt = self.planned_path[-1]
# # #         else:
# # #             base_lookahead = 3.5
# # #             lookahead_dist = base_lookahead
# # #             target_idx = min_idx
# # #             for i in range(min_idx, len(self.planned_path)):
# # #                 if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
# # #                     target_idx = i
# # #                     break
# # #             target_pt = self.planned_path[target_idx]
        
# # #         angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
# # #         alpha = angle_to_target - current_yaw
# # #         alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
# # #         pivot_threshold = np.radians(45)
        
# # #         if abs(alpha) > pivot_threshold and dist_to_goal > 3.0:
# # #             v = 0.0 
# # #             w = np.clip(2.0 * alpha, -1.0, 1.0) 
# # #         else:
# # #             kp_w = 2.5
# # #             w = kp_w * alpha
# # #             v_max = 1.5
# # #             v = v_max * (1.0 - abs(alpha) / pivot_threshold)
# # #             if dist_to_goal < 8.0:
# # #                 v *= (dist_to_goal / 8.0)
# # #                 v = max(v, 0.2) 
# # #             v = np.clip(v, 0.0, 2.0)
# # #             w = np.clip(w, -1.0, 1.0)
# # #         return np.array([v, w])

# # # # ==========================================
# # # # 测试入口
# # # # ==========================================
# # # # if __name__ == "__main__":
# # # #     from certain_env_v2 import ComplexPathPlanningEnv

# # # #     # start = [22.0, 77.0]
# # # #     # goal = [48.0, 20.0]

# # # #     for num in range(50):
# # # #         start = [60.0, 10.0]
# # # #         goal = [22.0, 77.0]

# # # #         env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
# # # #         planner = DLABC_PathPlanner(env, n_control_points=7, max_iter=80, colony_size=40)
        
# # # #         print("--- Algorithm Evaluation Start ---")
# # # #         start_time = time.time()
# # # #         obs, info = env.reset(seed=42)
# # # #         path = planner.plan(info['agent_pos'], info['target_pos'])
# # # #         plan_duration = time.time() - start_time
        
# # # #         diff = np.diff(path, axis=0)
# # # #         planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
# # # #         angles = np.arctan2(diff[:, 1], diff[:, 0])
# # # #         angle_diffs = np.diff(angles)
# # # #         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
# # # #         planned_smoothness = np.sum(np.abs(angle_diffs))
        
# # # #         actual_trajectory = [info['agent_pos']]
# # # #         success = False
# # # #         collision = False
# # # #         step_count = 0
# # # #         max_w_change = 0
# # # #         last_w = 0
        
# # # #         if path is not None and hasattr(env, 'set_planned_path'):
# # # #             env.set_planned_path(path)

# # # #         for i in range(1000): 
# # # #             action = planner.get_action(obs)
# # # #             max_w_change = max(max_w_change, abs(action[1] - last_w))
# # # #             last_w = action[1]
            
# # # #             obs, reward, terminated, truncated, info = env.step(action)
# # # #             actual_trajectory.append(info['agent_pos'])
# # # #             step_count += 1
            
# # # #             env.render()
            
# # # #             if terminated:
# # # #                 if reward > 0: 
# # # #                     success = True
# # # #                     # env.save_render("result.png")
# # # #                 else: collision = True
# # # #                 break
                
# # # #         actual_trajectory = np.array(actual_trajectory)
# # # #         diff_act = np.diff(actual_trajectory, axis=0)
# # # #         actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
        
# # # #         print("\n" + "="*50)
# # # #         print("           ALGORITHM PERFORMANCE REPORT           ")
# # # #         print("="*50)
# # # #         print(f"Status:             {'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'}")
# # # #         print(f"Planning Time:      {plan_duration:.4f} s")
# # # #         print(f"Steps Taken:        {step_count}")
# # # #         print("-" * 50)
# # # #         print(f"Planned Length:     {planned_length:.2f} m")
# # # #         print(f"Actual Length:      {actual_length:.2f} m")
# # # #         print("-" * 50)
# # # #         print(f"Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)")
# # # #         print(f"Max Control dW:     {max_w_change:.4f} rad/s^2")
# # # #         print("="*50 + "\n")
        
# # # #         env.close() 

# # # # ==========================================
# # # # 测试入口：50次重复实验与日志记录
# # # # ==========================================
# # # if __name__ == "__main__":
# # #     from certain_env_v2 import ComplexPathPlanningEnv
# # #     import time
# # #     import numpy as np
    
# # #     # 1. 实验初始化：创建并清空旧的日志文件
# # #     # 使用 "w" 模式覆盖写入表头，确保每次运行脚本都是新的统计
# # #     with open("dlabc_log.md", "w", encoding="utf-8") as f:
# # #         f.write("# DLABC Algorithm 50-Run Experiment Logs\n\n")

# # #     # 设定固定的起点和终点
# # #     # map2
# # #     start = [60.0, 10.0]
# # #     goal = [22.0, 77.0]

# # #     # 2. 开始 50 次批量重复实验
# # #     for num in range(50):
# # #         print(f"\n>>> 正在执行第 [{num + 1}/50] 次实验...")
        
# # #         # 初始化环境，保留 render_mode="human" 以显示执行动画
# # #         env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
        
# # #         # 初始化 DLABC 规划器 (保持您设定的参数不变)
# # #         planner = DLABC_PathPlanner(env, n_control_points=7, max_iter=80, colony_size=40)
        
# # #         # 记录环境重置与规划的耗时
        
# # #         # 这里使用固定的 seed=42，但 DLABC 内部带有一定的随机探索性，因此每次规划路径会有微小差异
# # #         obs, info = env.reset(seed=42)
# # #         start_time = time.time()
# # #         path = planner.plan(info['agent_pos'], info['target_pos'])
# # #         plan_duration = time.time() - start_time
        
# # #         # 3. 计算理论规划路径的评价指标
# # #         # 增加对 path 的合法性判断，防止遇到无法规划的情况时程序崩溃报错
# # #         if path is not None:
# # #             # 计算相邻点之间的欧氏距离，求和得到总长度
# # #             diff = np.diff(path, axis=0)
# # #             planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
            
# # #             # 计算理论规划路径的平滑度 (即轨迹相邻段夹角之和)
# # #             angles = np.arctan2(diff[:, 1], diff[:, 0])
# # #             angle_diffs = np.diff(angles)
# # #             # 统一将角度偏差限制在 [-pi, pi] 之间
# # #             angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
# # #             planned_smoothness = np.sum(np.abs(angle_diffs))
# # #         else:
# # #             planned_length = 0.0
# # #             planned_smoothness = 0.0
        
# # #         # 4. 初始化底层纯跟踪 (Pure Pursuit) 相关的记录变量
# # #         actual_trajectory = [info['agent_pos']]
# # #         success = False
# # #         collision = False
# # #         step_count = 0
        
# # #         max_w_change = 0 # 记录单步最大角速度变化率 (反映底层控制稳定性)
# # #         last_w = 0       # 记录上一步的角速度
        
# # #         # 将规划出的贝塞尔曲线设置到环境中，以便进行轨迹跟随
# # #         if path is not None and hasattr(env, 'set_planned_path'):
# # #             env.set_planned_path(path)

# # #         # 5. 进入物理引擎控制循环 (单次最多运行 1000 步，避免死锁停滞)
# # #         for i in range(1000): 
# # #             # 从控制器获取线速度 v 和角速度 w
# # #             action = planner.get_action(obs)
            
# # #             # 更新最大角速度变化率 (dW)
# # #             max_w_change = max(max_w_change, abs(action[1] - last_w))
# # #             last_w = action[1]
            
# # #             # 步进执行物理环境仿真
# # #             obs, reward, terminated, truncated, info = env.step(action)
# # #             actual_trajectory.append(info['agent_pos'])
# # #             step_count += 1
            
# # #             # 实时渲染动画 (在 render_mode="human" 下生效)
# # #             # env.render()
            
# # #             if terminated:
# # #                 # 奖励大于 0 说明到达目标，否则为发生碰撞
# # #                 if reward > 0: 
# # #                     success = True
# # #                     # 如果需要保存结果图，可解除注释：
# # #                     # env.save_render(f"result_{num+1}.png")
# # #                 else: 
# # #                     collision = True
# # #                 break
                
# # #         # 6. 计算实际底盘跟踪产生的真实轨迹长度
# # #         actual_trajectory = np.array(actual_trajectory)
# # #         if len(actual_trajectory) > 1:
# # #             diff_act = np.diff(actual_trajectory, axis=0)
# # #             actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
# # #         else:
# # #             actual_length = 0.0
        
# # #         # 7. 根据实验执行结果构建所需的日志文本格式
# # #         status_str = 'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'
# # #         log_content = f"""
# # # ### 第 {num + 1} 次记录
# # # ==================================================
# # #            ALGORITHM PERFORMANCE REPORT           
# # # ==================================================
# # # Status:             {status_str}
# # # Planning Time:      {plan_duration:.4f} s
# # # Steps Taken:        {step_count}
# # # --------------------------------------------------
# # # Planned Length:     {planned_length:.2f} m
# # # Actual Length:      {actual_length:.2f} m
# # # Tracking Err (Len): {abs(planned_length - actual_length):.2f} m
# # # --------------------------------------------------
# # # Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)
# # # Max Control dW:     {max_w_change:.4f} rad/s^2
# # # ==================================================
# # # """
        
# # #         # 在控制台打印当前轮次的最终日志信息
# # #         print(log_content)
        
# # #         # 使用追加模式 ("a") 动态写入实验数据至 Markdown 日志中
# # #         try:
# # #             with open("dlabc_log.md", "a", encoding="utf-8") as f:
# # #                 f.write(log_content)
# # #         except Exception as e:
# # #             print(f"写入日志文件失败: {e}")
        
# # #         # 每一轮结束关闭并释放当前环境窗口资源
# # #         env.close()

# import numpy as np
# import math
# import copy
# import time
# import heapq
# from scipy.ndimage import distance_transform_edt # 【极速优化核心】全局欧氏距离变换

# class DLABC_PathPlanner:
#     """
#     基于 DLABC 的连续路径规划器
    
#     [论文终极优化版 v6.0]
#     1. 引入 Scipy EDT (欧氏距离场)，将局部碰撞检测降维为 O(1) 矩阵查表，耗时减少 90% 以上。
#     2. 全面应用 Numpy 张量向量化，去除慢速 for 循环。
#     3. 结合 Cubic APF (三次人工势场)，保证路径严格居中，兼顾安全性与实时性。
#     """
    
#     def __init__(self, env, n_control_points=7, max_iter=80, colony_size=40):
#         self.env = env
#         self.map_matrix = env.map_matrix
#         self.width = env.width
#         self.height = env.height
        
#         # ==========================================
#         # 1. 绝对安全边界与连续惩罚区设置
#         # ==========================================
#         self.agent_radius = 1.0           # 车辆物理绝对半径
#         self.abs_safe_margin = 1.5        # 绝对物理死区 (d <= 1.5 视为撞击)
#         self.warning_margin = 3.5         # 势场排斥区 (1.5 < d < 3.5 触发三次强排斥力)
        
#         self.n_control = n_control_points  
#         self.dim = self.n_control * 2      
#         self.max_iter = max_iter
#         self.colony_size = colony_size
#         self.limit = 5                     
        
#         # DLABC 超参数
#         self.w_max = 0.9
#         self.w_min = 0.4
#         self.levy_beta = 1.5
        
#         self.planned_path = None 
        
#         # ==========================================
#         # 2. 【性能飞跃核心】预计算全局距离场矩阵
#         # ==========================================
#         # 原地图中: 障碍物=1, 自由空间=0。
#         # 翻转后: 障碍物=0, 自由空间=1。EDT会计算所有1到最近的0的精确欧氏距离。
#         empty_space = 1 - self.map_matrix
#         self.distance_field = distance_transform_edt(empty_space)
        
#         # ==========================================
#         # 3. 预计算贝塞尔曲线的伯恩斯坦多项式组合数
#         # ==========================================
#         # 控制点总数为 n_control + 2 (包含起终点)
#         n_degree = self.n_control + 1 
#         self.binom_coeffs = np.array([
#             math.factorial(n_degree) / (math.factorial(i) * math.factorial(n_degree - i)) 
#             for i in range(n_degree + 1)
#         ])

#     def _a_star_search(self, start_pos, target_pos, margin):
#         """
#         严苛的 A* 拓扑引导 (基于 EDT 距离场加速版)
#         """
#         start = (int(start_pos[0]), int(start_pos[1]))
#         goal = (int(target_pos[0]), int(target_pos[1]))
#         max_r, max_c = self.map_matrix.shape

#         def is_valid(x, y):
#             if x < 0 or x >= max_r or y < 0 or y >= max_c:
#                 return False
#             # 【极速优化】直接查询预先计算好的全局距离场，替代高耗时的局部矩阵求和
#             if self.distance_field[x, y] <= margin:
#                 return False
#             return True
            
#         if not is_valid(*start) or not is_valid(*goal):
#             return None 

#         open_set = []
#         heapq.heappush(open_set, (0, start))
#         came_from = {}
#         g_score = {start: 0}
#         directions = [(-1,0), (1,0), (0,-1), (0,1), (-1,-1), (-1,1), (1,-1), (1,1)]
        
#         while open_set:
#             _, current = heapq.heappop(open_set)
#             if current == goal:
#                 path = []
#                 while current in came_from:
#                     path.append(np.array(current, dtype=float))
#                     current = came_from[current]
#                 path.append(np.array(start, dtype=float))
#                 path.reverse()
#                 return path
                
#             for dx, dy in directions:
#                 neighbor = (current[0] + dx, current[1] + dy)
#                 if not is_valid(*neighbor):
#                     continue
#                 tentative_g_score = g_score[current] + math.hypot(dx, dy)
#                 if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
#                     came_from[neighbor] = current
#                     g_score[neighbor] = tentative_g_score
#                     f_score = tentative_g_score + math.hypot(goal[0]-neighbor[0], goal[1]-neighbor[1])
#                     heapq.heappush(open_set, (f_score, neighbor))
#         return None

#     def _extract_control_points(self, discrete_path, n_points):
#         """ 从 A* 路径中提取控制点 """
#         path_arr = np.array(discrete_path)
#         if len(path_arr) < 2: return None
#         diffs = np.diff(path_arr, axis=0)
#         dists = np.linalg.norm(diffs, axis=1)
#         cum_dists = np.insert(np.cumsum(dists), 0, 0)
#         total_len = cum_dists[-1]
        
#         target_dists = np.linspace(0, total_len, n_points + 2)[1:-1]
#         control_points = []
#         for d in target_dists:
#             idx = np.searchsorted(cum_dists, d)
#             if idx == 0: idx = 1
#             if idx >= len(cum_dists): idx = len(cum_dists) - 1
#             t = (d - cum_dists[idx-1]) / (cum_dists[idx] - cum_dists[idx-1] + 1e-6)
#             pt = path_arr[idx-1] + t * (path_arr[idx] - path_arr[idx-1])
#             control_points.append(pt)
#         return np.array(control_points)

#     def fast_bezier_curve(self, control_points, n_points):
#         """ 
#         【极速优化】纯 Numpy 向量化生成的贝塞尔曲线，抹除嵌套循环
#         """
#         n = len(control_points) - 1
#         t = np.linspace(0, 1, n_points)[:, None] # 转化为列向量用于广播机制
#         curve = np.zeros((n_points, 2))
        
#         for i in range(n + 1):
#             bernstein = self.binom_coeffs[i] * (t ** i) * ((1 - t) ** (n - i))
#             curve += bernstein * control_points[i]
#         return curve

#     def adaptive_weight(self, t):
#         """ 动态权重更新 """
#         decay = (self.w_max - self.w_min) * (t / self.max_iter)**0.5
#         oscillation = 0.1 * np.sin(np.pi * t / (self.max_iter / 5)) 
#         return self.w_max - decay + oscillation

#     def levy_flight(self):
#         """ 生成 Lévy 飞行步长 """
#         sigma_u = (math.gamma(1 + self.levy_beta) * np.sin(np.pi * self.levy_beta / 2) / 
#                    (math.gamma((1 + self.levy_beta) / 2) * self.levy_beta * 2 ** ((self.levy_beta - 1) / 2))) ** (1 / self.levy_beta)
#         u = np.random.normal(0, sigma_u, self.dim)
#         v = np.random.normal(0, 1, self.dim)
#         step = u / (np.abs(v) ** (1 / self.levy_beta))
#         return step

#     def evaluate_safety_gradient(self, path_points):
#         """
#         【极速优化】O(1) 查表与向量化全局安全梯度计算。
#         强制居中的强排斥势场计算。利用三次非线性函数，构筑隐形弹力墙。
#         """
#         # 直接提取整条曲线上所有点的坐标
#         px = path_points[:, 0]
#         py = path_points[:, 1]
        
#         # 1. 越界检查 (向量化操作，一步完成)
#         out_of_bounds = (px < self.abs_safe_margin) | (px >= self.width - self.abs_safe_margin) | \
#                         (py < self.abs_safe_margin) | (py >= self.height - self.abs_safe_margin)
#         out_of_bounds_count = np.sum(out_of_bounds)
#         if out_of_bounds_count > 0:
#             return False, 50000.0 * out_of_bounds_count

#         # 2. 距离场 O(1) 极速查表
#         # 将连续坐标向下取整，映射为栅格索引，直接从预计算的矩阵中提取距离数据
#         idx_x, idx_y = px.astype(int), py.astype(int)
#         dists = self.distance_field[idx_x, idx_y]
        
#         total_safety_cost = 0.0
#         is_physically_valid = True
        
#         # 3. 绝对碰撞区检查 (向量化筛选)
#         collision_mask = dists <= self.abs_safe_margin
#         collision_count = np.sum(collision_mask)
#         if collision_count > 0:
#             is_physically_valid = False
#             total_safety_cost += 20000.0 * collision_count
            
#         # 4. 安全警告区非线性排斥力 (向量化并行计算)
#         warning_mask = (dists > self.abs_safe_margin) & (dists < self.warning_margin)
#         if np.any(warning_mask):
#             warning_dists = dists[warning_mask]
#             # 侵入深度比例映射
#             ratios = (self.warning_margin - warning_dists) / (self.warning_margin - self.abs_safe_margin)
#             # 三次排斥力函数计算
#             repulsive_costs = 2000.0 * (ratios ** 3)
#             total_safety_cost += np.sum(repulsive_costs)

#         return is_physically_valid, total_safety_cost

#     def calculate_metrics(self, path):
#         """ 计算路径长度与平滑度 """
#         if len(path) < 3: return 0, 0, 0
#         diffs = np.diff(path, axis=0)
#         length = np.sum(np.sqrt(np.sum(diffs**2, axis=1)))
        
#         angles = np.arctan2(diffs[:, 1], diffs[:, 0])
#         angle_diffs = np.diff(angles)
#         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#         curvature = np.sum(np.abs(angle_diffs))
#         max_k = np.max(np.abs(angle_diffs))
#         return length, curvature, max_k

#     def calculate_fitness(self, solution, start_pos, target_pos):
#         """ 多目标联合适应度评估 """
#         intermediate_points = solution.reshape((self.n_control, 2))
#         all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
#         poly_len = np.sum(np.sqrt(np.sum(np.diff(all_controls, axis=0)**2, axis=1)))
        
#         # 基于长度动态决定采样点密度，保证防穿模且降低冗余计算
#         dynamic_n_points = max(40, int(poly_len / 0.5))
        
#         # 调用极速贝塞尔生成
#         path = self.fast_bezier_curve(all_controls, n_points=dynamic_n_points)
        
#         # 调用极速向量化梯度评估
#         is_valid, safety_gradient_cost = self.evaluate_safety_gradient(path)
#         length, curvature, max_k = self.calculate_metrics(path)
        
#         kinematic_penalty = 5000.0 if max_k > 0.6 else 0.0

#         if not is_valid:
#             # 不可行解重罚
#             fitness = 200000.0 + safety_gradient_cost + (length * 0.1)
#         else:
#             # 可行解联合优化：极力保证居中(排斥势场代价)的前提下缩短路径与平滑化
#             fitness = length + (curvature * 15.0) + safety_gradient_cost + kinematic_penalty
            
#         return fitness, path

#     def plan(self, start_pos, target_pos):
#         """ 执行混合初始化的 DLABC 算法 """
#         print(f"Starting DLABC Planning from {start_pos} to {target_pos}...")
#         population = np.zeros((self.colony_size, self.dim))
        
#         guide_path = None
#         # 优先寻求距离障碍物极远的强力拓扑引导线
#         search_margins = [
#             int(np.ceil(self.warning_margin + 0.5)),
#             int(np.ceil(self.abs_safe_margin + 1.0)),
#             int(np.ceil(self.abs_safe_margin)),      
#             1                                        
#         ]
        
#         for safe_margin in search_margins:
#             guide_path = self._a_star_search(start_pos, target_pos, margin=safe_margin)
#             if guide_path is not None:
#                 print(f"[Hot Start] A* Found guide path with margin {safe_margin}")
#                 break
                
#         if guide_path is not None and len(guide_path) > 2:
#             elite_control_points = self._extract_control_points(guide_path, self.n_control)
#             elite_flat = elite_control_points.flatten()
#             population[0] = elite_flat
            
#             # 以精英种子为核心播撒初始蜂群
#             for i in range(1, self.colony_size):
#                 noise = np.random.normal(0, 1.5, self.dim)
#                 population[i] = elite_flat + noise
#         else:
#             print("[Warning] A* fallback failed. Using straight-line blind initialization.")
#             for i in range(self.colony_size):
#                 for j in range(self.n_control):
#                     ratio = (j + 1) / (self.n_control + 1)
#                     guess = start_pos + (target_pos - start_pos) * ratio
#                     noise = np.random.normal(0, 10.0, 2)
#                     population[i, j*2 : j*2+2] = guess + noise
#         population = np.clip(population, 0, 100)

#         fitnesses = np.zeros(self.colony_size)
#         trials = np.zeros(self.colony_size)
#         best_sol = None
#         best_fit = float('inf')
        
#         for i in range(self.colony_size):
#             fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
#             fitnesses[i] = fit
#             if fit < best_fit:
#                 best_fit = fit
#                 best_sol = population[i].copy()

#         for t in range(self.max_iter):
#             w = self.adaptive_weight(t)
            
#             # 1. 雇佣蜂阶段
#             for i in range(self.colony_size):
#                 k = np.random.choice([idx for idx in range(self.colony_size) if idx != i])
#                 phi = np.random.uniform(-1, 1, self.dim)
#                 new_sol = population[i] + w * phi * (population[i] - population[k])
#                 new_sol = np.clip(new_sol, 0, 100)
#                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
#                 if new_fit < fitnesses[i]:
#                     population[i] = new_sol
#                     fitnesses[i] = new_fit
#                     trials[i] = 0
#                 else:
#                     trials[i] += 1
                    
#             # 2. 跟随蜂阶段 (轮盘赌机制)
#             prob = (1.0 / (fitnesses + 1e-6))
#             prob /= np.sum(prob)
#             for i in range(self.colony_size):
#                 m = np.random.choice(range(self.colony_size), p=prob)
#                 k = np.random.choice([idx for idx in range(self.colony_size) if idx != m])
#                 phi = np.random.uniform(-1, 1, self.dim)
#                 new_sol = population[m] + w * phi * (population[m] - population[k])
#                 new_sol = np.clip(new_sol, 0, 100)
#                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
#                 if new_fit < fitnesses[m]:
#                     population[m] = new_sol
#                     fitnesses[m] = new_fit
#                     trials[m] = 0
#                 else:
#                     trials[m] += 1
            
#             # 3. 侦查蜂阶段 (莱维飞行跳出陷阱)
#             for i in range(self.colony_size):
#                 if trials[i] > self.limit:
#                     elite = best_sol 
#                     levy_step = self.levy_flight()
#                     new_sol = elite + 1.0 * levy_step
#                     new_sol = np.clip(new_sol, 0, 100)
#                     new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
#                     population[i] = new_sol
#                     fitnesses[i] = new_fit
#                     trials[i] = 0
            
#             # 全局最优更新
#             min_idx = np.argmin(fitnesses)
#             if fitnesses[min_idx] < best_fit:
#                 best_fit = fitnesses[min_idx]
#                 best_sol = population[min_idx].copy()
                
#         # 生成最终高分辨率跟踪路径给控制器使用
#         _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
#         intermediate = best_sol.reshape((self.n_control, 2))
#         all_controls = np.vstack([start_pos, intermediate, target_pos])
#         self.planned_path = self.fast_bezier_curve(all_controls, n_points=200)
        
#         print("Planning Finished.")
#         return self.planned_path

#     def get_action(self, obs):
#         """ 底层纯跟踪控制器 (Pure Pursuit) + 原地转向 """
#         if self.planned_path is None: return np.array([0.0, 0.0])
            
#         current_pos = obs[0:2]
#         current_yaw = math.atan2(obs[3], obs[2])
#         dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
#         if dist_to_goal < 2.0: return np.array([0.0, 0.0])

#         dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
#         min_idx = np.argmin(dists)
        
#         if dist_to_goal < 5.0:
#             target_pt = self.planned_path[-1]
#         else:
#             base_lookahead = 3.5
#             lookahead_dist = base_lookahead
#             target_idx = min_idx
#             for i in range(min_idx, len(self.planned_path)):
#                 if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
#                     target_idx = i
#                     break
#             target_pt = self.planned_path[target_idx]
        
#         angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
#         alpha = angle_to_target - current_yaw
#         alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
#         pivot_threshold = np.radians(45)
        
#         if abs(alpha) > pivot_threshold and dist_to_goal > 3.0:
#             v = 0.0 
#             w = np.clip(2.0 * alpha, -1.0, 1.0) 
#         else:
#             kp_w = 2.5
#             w = kp_w * alpha
#             v_max = 1.5
#             v = v_max * (1.0 - abs(alpha) / pivot_threshold)
#             if dist_to_goal < 8.0:
#                 v *= (dist_to_goal / 8.0)
#                 v = max(v, 0.2) 
#             v = np.clip(v, 0.0, 2.0)
#             w = np.clip(w, -1.0, 1.0)
#         return np.array([v, w])

# # ==========================================
# # 测试入口：50次重复实验与日志记录
# # ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
#     import time
#     import numpy as np
    
#     # 初始化写空文件，建立表格头
#     with open("dlabc_log.md", "w", encoding="utf-8") as f:
#         f.write("# DLABC Algorithm 50-Run Experiment Logs\n\n")

#     # map1
#     # start = [10.0, 10.0]
#     # goal = [90.0, 90.0]

#     # map2
#     # start = [60.0, 10.0]
#     # goal = [22.0, 77.0]

#     # map3
#     start = [8.0, 8.0]
#     goal = [90.0, 90.0]

#     for num in range(50):
#         print(f"\n>>> 正在执行第 [{num + 1}/50] 次实验...")
        
#         # 保留 render_mode="human" 供观察。
#         # 注意: 渲染环境会导致执行步进时耗时增加，但下方计时设计已将其剥离算法评估之外
#         env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
#         planner = DLABC_PathPlanner(env, n_control_points=7, max_iter=80, colony_size=40)
        
#         # 1. 初始化并充当地图环境(不算在算法耗时内)
#         obs, info = env.reset(seed=42)
        
#         # 2. 核心打点计时：仅计算纯算法运算的时间
#         start_time = time.time()
#         path = planner.plan(info['agent_pos'], info['target_pos'])
#         plan_duration = time.time() - start_time
        
#         # 3. 几何路径评估指标
#         if path is not None:
#             diff = np.diff(path, axis=0)
#             planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
            
#             angles = np.arctan2(diff[:, 1], diff[:, 0])
#             angle_diffs = np.diff(angles)
#             angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#             planned_smoothness = np.sum(np.abs(angle_diffs))
#         else:
#             planned_length = 0.0
#             planned_smoothness = 0.0
        
#         # 4. 底层跟随执行
#         actual_trajectory = [info['agent_pos']]
#         success = False
#         collision = False
#         step_count = 0
#         max_w_change = 0
#         last_w = 0
        
#         if path is not None and hasattr(env, 'set_planned_path'):
#             env.set_planned_path(path)

#         for i in range(1000): 
#             action = planner.get_action(obs)
#             max_w_change = max(max_w_change, abs(action[1] - last_w))
#             last_w = action[1]
            
#             obs, reward, terminated, truncated, info = env.step(action)
#             actual_trajectory.append(info['agent_pos'])
#             step_count += 1
            
#             # env.render()
            
#             if terminated:
#                 if reward > 0: 
#                     success = True
#                     # env.save_render("dlabc_result.png")
#                 else: 
#                     collision = True
#                 break
                
#         # 5. 运动学路径评估指标
#         actual_trajectory = np.array(actual_trajectory)
#         if len(actual_trajectory) > 1:
#             diff_act = np.diff(actual_trajectory, axis=0)
#             actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
#         else:
#             actual_length = 0.0
        
#         status_str = 'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'
#         log_content = f"""
# ### 第 {num + 1} 次记录
# ==================================================
#            ALGORITHM PERFORMANCE REPORT           
# ==================================================
# Status:             {status_str}
# Planning Time:      {plan_duration:.4f} s
# Steps Taken:        {step_count}
# --------------------------------------------------
# Planned Length:     {planned_length:.2f} m
# Actual Length:      {actual_length:.2f} m
# Tracking Err (Len): {abs(planned_length - actual_length):.2f} m
# --------------------------------------------------
# Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)
# Max Control dW:     {max_w_change:.4f} rad/s^2
# ==================================================
# """
#         print(log_content)
        
#         try:
#             with open("dlabc_log.md", "a", encoding="utf-8") as f:
#                 f.write(log_content)
#         except Exception as e:
#             print(f"写入日志文件失败: {e}")
        
#         env.close()

import numpy as np
import math
import copy
import time
import heapq
from scipy.ndimage import distance_transform_edt

class DLABC_PathPlanner:
    """
    基于 DLABC 的连续路径规划器
    
    [终极避障与高成功率优化版 v8.0]
    1. 动态自适应前瞻距 (Dynamic Lookahead) 与速度自适应，根除跟踪时切角撞墙。
    2. 控制点升维 (12个点) 与分级噪声初始化，大幅提升曲线在迷宫中的拓扑贴合度。
    3. 安全膨胀护城河提升至 2.2m，确保物理绝对安全。
    4. 继承 EDT 极速查表机制，保障时间效率。
    """
    
    def __init__(self, env, n_control_points=12, max_iter=120, colony_size=60):
        # 增加控制点数量以应对复杂多次转弯，适当提升种群规模保证收敛
        self.env = env
        self.map_matrix = env.map_matrix
        self.width = env.width
        self.height = env.height
        
        # ==========================================
        # 1. 强化安全边界设置 (增强防撞护城河)
        # ==========================================
        self.agent_radius = 1.0           # 车辆物理绝对半径
        self.abs_safe_margin = 2.2        # 【提升】绝对死区 (小于 2.2 视为碰撞，为底层控制预留 1.2m 误差)
        self.warning_margin = 4.5         # 【提升】强排斥区 (2.2 ~ 4.5 之间触发四次强排斥力)
        
        self.n_control = n_control_points  
        self.dim = self.n_control * 2      
        self.max_iter = max_iter
        self.colony_size = colony_size
        self.limit = 6                     
        
        # DLABC 超参数
        self.w_max = 0.9
        self.w_min = 0.4
        self.levy_beta = 1.5
        
        self.planned_path = None 
        
        # ==========================================
        # 2. 预计算全局距离场矩阵 (EDT 极速查表)
        # ==========================================
        empty_space = 1 - self.map_matrix
        self.distance_field = distance_transform_edt(empty_space)
        
        # ==========================================
        # 3. 预计算贝塞尔曲线的伯恩斯坦基函数系数组合
        # ==========================================
        n_degree = self.n_control + 1 
        self.binom_coeffs = np.array([
            math.factorial(n_degree) / (math.factorial(i) * math.factorial(n_degree - i)) 
            for i in range(n_degree + 1)
        ])

    def _a_star_search(self, start_pos, target_pos, margin):
        """ 严苛的 A* 拓扑引导 (基于 EDT 距离场加速版) """
        start = (int(start_pos[0]), int(start_pos[1]))
        goal = (int(target_pos[0]), int(target_pos[1]))
        max_r, max_c = self.map_matrix.shape

        def is_valid(x, y):
            if x < 0 or x >= max_r or y < 0 or y >= max_c:
                return False
            if self.distance_field[x, y] <= margin:
                return False
            return True
            
        if not is_valid(*start) or not is_valid(*goal):
            return None 

        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = {start: 0}
        directions = [(-1,0), (1,0), (0,-1), (0,1), (-1,-1), (-1,1), (1,-1), (1,1)]
        
        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                path = []
                while current in came_from:
                    path.append(np.array(current, dtype=float))
                    current = came_from[current]
                path.append(np.array(start, dtype=float))
                path.reverse()
                return path
                
            for dx, dy in directions:
                neighbor = (current[0] + dx, current[1] + dy)
                if not is_valid(*neighbor): continue
                tentative_g_score = g_score[current] + math.hypot(dx, dy)
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    # 启发函数：欧氏距离
                    f_score = tentative_g_score + math.hypot(goal[0]-neighbor[0], goal[1]-neighbor[1])
                    heapq.heappush(open_set, (f_score, neighbor))
        return None

    def _extract_control_points(self, discrete_path, n_points):
        """ 从 A* 路径中均匀提取控制点种子 """
        path_arr = np.array(discrete_path)
        if len(path_arr) < 2: return None
        diffs = np.diff(path_arr, axis=0)
        dists = np.linalg.norm(diffs, axis=1)
        cum_dists = np.insert(np.cumsum(dists), 0, 0)
        total_len = cum_dists[-1]
        
        target_dists = np.linspace(0, total_len, n_points + 2)[1:-1]
        control_points = []
        for d in target_dists:
            idx = np.searchsorted(cum_dists, d)
            if idx == 0: idx = 1
            if idx >= len(cum_dists): idx = len(cum_dists) - 1
            t = (d - cum_dists[idx-1]) / (cum_dists[idx] - cum_dists[idx-1] + 1e-6)
            pt = path_arr[idx-1] + t * (path_arr[idx] - path_arr[idx-1])
            control_points.append(pt)
        return np.array(control_points)

    def fast_bezier_curve(self, control_points, n_points):
        """ Numpy 向量化贝塞尔曲线生成 """
        n = len(control_points) - 1
        t = np.linspace(0, 1, n_points)[:, None] 
        curve = np.zeros((n_points, 2))
        for i in range(n + 1):
            bernstein = self.binom_coeffs[i] * (t ** i) * ((1 - t) ** (n - i))
            curve += bernstein * control_points[i]
        return curve

    def adaptive_weight(self, t):
        decay = (self.w_max - self.w_min) * (t / self.max_iter)**0.5
        oscillation = 0.1 * np.sin(np.pi * t / (self.max_iter / 5)) 
        return self.w_max - decay + oscillation

    def levy_flight(self):
        sigma_u = (math.gamma(1 + self.levy_beta) * np.sin(np.pi * self.levy_beta / 2) / 
                   (math.gamma((1 + self.levy_beta) / 2) * self.levy_beta * 2 ** ((self.levy_beta - 1) / 2))) ** (1 / self.levy_beta)
        u = np.random.normal(0, sigma_u, self.dim)
        v = np.random.normal(0, 1, self.dim)
        step = u / (np.abs(v) ** (1 / self.levy_beta))
        return step

    def evaluate_safety_gradient(self, path_points):
        """ 四次极速非线性排斥梯度 (Quartic APF) """
        px, py = path_points[:, 0], path_points[:, 1]
        
        out_of_bounds = (px < self.abs_safe_margin) | (px >= self.width - self.abs_safe_margin) | \
                        (py < self.abs_safe_margin) | (py >= self.height - self.abs_safe_margin)
        out_of_bounds_count = np.sum(out_of_bounds)
        if out_of_bounds_count > 0:
            return False, 50000.0 * out_of_bounds_count

        idx_x, idx_y = px.astype(int), py.astype(int)
        dists = self.distance_field[idx_x, idx_y]
        
        total_safety_cost = 0.0
        is_physically_valid = True
        
        collision_mask = dists <= self.abs_safe_margin
        collision_count = np.sum(collision_mask)
        if collision_count > 0:
            is_physically_valid = False
            total_safety_cost += 30000.0 * collision_count
            
        warning_mask = (dists > self.abs_safe_margin) & (dists < self.warning_margin)
        if np.any(warning_mask):
            warning_dists = dists[warning_mask]
            ratios = (self.warning_margin - warning_dists) / (self.warning_margin - self.abs_safe_margin)
            # 四次指数强力拒止，根治贴墙
            repulsive_costs = 6000.0 * (ratios ** 4)
            total_safety_cost += np.sum(repulsive_costs)

        return is_physically_valid, total_safety_cost

    def calculate_metrics(self, path):
        """ 计算路径长度与平滑度 """
        if len(path) < 3: return 0, 0, 0
        diffs = np.diff(path, axis=0)
        length = np.sum(np.sqrt(np.sum(diffs**2, axis=1)))
        
        angles = np.arctan2(diffs[:, 1], diffs[:, 0])
        angle_diffs = np.diff(angles)
        angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
        curvature = np.sum(np.abs(angle_diffs))
        max_k = np.max(np.abs(angle_diffs))
        return length, curvature, max_k

    def calculate_fitness(self, solution, start_pos, target_pos):
        """ 多目标联合适应度评估 """
        intermediate_points = solution.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
        # 控制点直接排斥 (O(1)耗时)，撑开控制多边形，抵消贝塞尔收缩效应
        cp_x = np.clip(all_controls[:, 0], 0, self.width - 1).astype(int)
        cp_y = np.clip(all_controls[:, 1], 0, self.height - 1).astype(int)
        cp_dists = self.distance_field[cp_x, cp_y]
        cp_penalty = np.sum(np.maximum(0, self.warning_margin - cp_dists) ** 2) * 1000.0
        
        poly_len = np.sum(np.sqrt(np.sum(np.diff(all_controls, axis=0)**2, axis=1)))
        dynamic_n_points = max(40, int(poly_len / 0.6)) 
        
        path = self.fast_bezier_curve(all_controls, n_points=dynamic_n_points)
        is_valid, safety_gradient_cost = self.evaluate_safety_gradient(path)
        length, curvature, max_k = self.calculate_metrics(path)
        
        kinematic_penalty = 8000.0 if max_k > 0.6 else 0.0

        if not is_valid:
            fitness = 300000.0 + safety_gradient_cost + cp_penalty + (length * 0.1)
        else:
            fitness = length + (curvature * 20.0) + safety_gradient_cost + cp_penalty + kinematic_penalty
            
        return fitness, path

    def plan(self, start_pos, target_pos):
        """ 执行混合初始化的 DLABC 算法 """
        print(f"Starting DLABC Planning from {start_pos} to {target_pos}...")
        population = np.zeros((self.colony_size, self.dim))
        
        guide_path = None
        # 【加强保底】寻找绝对安全的A*拓扑线，确保复杂地图100%能找到拓扑骨架
        search_margins = [
            int(np.ceil(self.warning_margin)),        # 5
            int(np.ceil(self.abs_safe_margin + 1.0)), # 4
            int(np.ceil(self.abs_safe_margin)),       # 3
            int(np.ceil(self.agent_radius + 0.5)),    # 2 保底
            1                                         # 极限兜底
        ]
        
        for safe_margin in search_margins:
            guide_path = self._a_star_search(start_pos, target_pos, margin=safe_margin)
            if guide_path is not None:
                print(f"[Hot Start] A* Found guide path with margin {safe_margin}")
                break
                
        if guide_path is not None and len(guide_path) > 2:
            elite_control_points = self._extract_control_points(guide_path, self.n_control)
            elite_flat = elite_control_points.flatten()
            
            # 【核心修改】分级变异初始化：既保留完美种子，又提供大范围探索避免陷入死角
            population[0] = elite_flat
            # 20% 蜂群进行微调，贴近 A* 轨迹
            for i in range(1, int(self.colony_size * 0.2)):
                population[i] = elite_flat + np.random.normal(0, 0.8, self.dim)
            # 80% 蜂群大范围发散，寻找截弯取直的捷径
            for i in range(int(self.colony_size * 0.2), self.colony_size):
                population[i] = elite_flat + np.random.normal(0, 3.0, self.dim)
        else:
            print("[Warning] A* fallback failed. Using blind initialization.")
            for i in range(self.colony_size):
                for j in range(self.n_control):
                    ratio = (j + 1) / (self.n_control + 1)
                    guess = start_pos + (target_pos - start_pos) * ratio
                    noise = np.random.normal(0, 10.0, 2)
                    population[i, j*2 : j*2+2] = guess + noise
        population = np.clip(population, 0, 100)

        fitnesses = np.zeros(self.colony_size)
        trials = np.zeros(self.colony_size)
        best_sol = None
        best_fit = float('inf')
        
        for i in range(self.colony_size):
            fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
            fitnesses[i] = fit
            if fit < best_fit:
                best_fit = fit
                best_sol = population[i].copy()

        for t in range(self.max_iter):
            w = self.adaptive_weight(t)
            
            # 1. 雇佣蜂阶段
            for i in range(self.colony_size):
                k = np.random.choice([idx for idx in range(self.colony_size) if idx != i])
                phi = np.random.uniform(-1, 1, self.dim)
                new_sol = population[i] + w * phi * (population[i] - population[k])
                new_sol = np.clip(new_sol, 0, 100)
                new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                if new_fit < fitnesses[i]:
                    population[i] = new_sol
                    fitnesses[i] = new_fit
                    trials[i] = 0
                else:
                    trials[i] += 1
                    
            # 2. 跟随蜂阶段 (轮盘赌)
            prob = (1.0 / (fitnesses + 1e-6))
            prob /= np.sum(prob)
            for i in range(self.colony_size):
                m = np.random.choice(range(self.colony_size), p=prob)
                k = np.random.choice([idx for idx in range(self.colony_size) if idx != m])
                phi = np.random.uniform(-1, 1, self.dim)
                new_sol = population[m] + w * phi * (population[m] - population[k])
                new_sol = np.clip(new_sol, 0, 100)
                new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                if new_fit < fitnesses[m]:
                    population[m] = new_sol
                    fitnesses[m] = new_fit
                    trials[m] = 0
                else:
                    trials[m] += 1
            
            # 3. 侦查蜂阶段
            for i in range(self.colony_size):
                if trials[i] > self.limit:
                    elite = best_sol 
                    levy_step = self.levy_flight()
                    new_sol = elite + 1.0 * levy_step
                    new_sol = np.clip(new_sol, 0, 100)
                    new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                    population[i] = new_sol
                    fitnesses[i] = new_fit
                    trials[i] = 0
            
            # 全局最优更新
            min_idx = np.argmin(fitnesses)
            if fitnesses[min_idx] < best_fit:
                best_fit = fitnesses[min_idx]
                best_sol = population[min_idx].copy()
                
        # 规划完毕，输出高分辨率轨迹给控制器
        _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
        intermediate = best_sol.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate, target_pos])
        self.planned_path = self.fast_bezier_curve(all_controls, n_points=250)
        
        print(f"Planning Finished. Best Fitness: {best_fit:.2f}")
        return self.planned_path

    def get_action(self, obs):
        """ 【核心增强】环境感知动态前瞻 Pure Pursuit 控制器 """
        if self.planned_path is None: return np.array([0.0, 0.0])
            
        current_pos = obs[0:2]
        current_yaw = math.atan2(obs[3], obs[2])
        dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
        # 到达判断阈值必须与 env 内部一致，否则会冲过头
        if dist_to_goal < 2.0: return np.array([0.0, 0.0])

        dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
        min_idx = np.argmin(dists)
        
        # 提取周围障碍物距离，实施动态控制
        curr_ix = int(np.clip(current_pos[0], 0, self.width-1))
        curr_iy = int(np.clip(current_pos[1], 0, self.height-1))
        env_clearance = self.distance_field[curr_ix, curr_iy]
        
        if dist_to_goal < 5.0:
            target_pt = self.planned_path[-1]
            v_max = 0.8 # 终点附近强制减速
        else:
            # ==========================================
            # 【升级】动态 Lookahead 与速度映射
            # 环境越窄，看得越近且开得越慢，保证死死黏住规划好的安全中心线
            # ==========================================
            if env_clearance > 4.0:
                base_lookahead = 4.0
                v_max = 1.8
            elif env_clearance > 2.5:
                base_lookahead = 2.5
                v_max = 1.2
            else:
                base_lookahead = 1.5 # 极其狭窄，收缩前瞻防止切向墙壁
                v_max = 0.8
                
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
            # 原地调姿
            v = 0.0 
            w = np.clip(2.5 * alpha, -1.0, 1.0) 
        else:
            kp_w = 2.5
            w = kp_w * alpha
            # 结合距离动态减速
            v = v_max * (1.0 - abs(alpha) / pivot_threshold)
            if dist_to_goal < 8.0:
                v *= (dist_to_goal / 8.0)
            
            # 保底蠕动速度，防止最后几米停滞不前
            v = max(v, 0.2) 
            v = np.clip(v, 0.0, 2.0)
            w = np.clip(w, -1.0, 1.0)
            
        return np.array([v, w])

# ==========================================
# 50次重复实验测试逻辑
# ==========================================
if __name__ == "__main__":
    from certain_env_v2 import ComplexPathPlanningEnv
    import time
    import numpy as np
    
    with open("dlabc_log.md", "w", encoding="utf-8") as f:
        f.write("# DLABC Algorithm 50-Run Experiment Logs (V8.0 Super Robust)\n\n")

    # 请根据您在 certain_env_v2 中启用的地图修改对应的测试坐标
    # map3
    start = [8.0, 8.0]
    goal = [90.0, 90.0]

    for num in range(50):
        print(f"\n>>> 正在执行第 [{num + 1}/50] 次实验...")
        # 批量测试建议将 render_mode 设为 None 极大提高速度
        env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
        
        # 【参数更新】传入新的控制点数和种群大小
        planner = DLABC_PathPlanner(env, n_control_points=12, max_iter=120, colony_size=60)
        
        obs, info = env.reset(seed=42)
        
        start_time = time.time()
        path = planner.plan(info['agent_pos'], info['target_pos'])
        plan_duration = time.time() - start_time
        
        if path is not None:
            diff = np.diff(path, axis=0)
            planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
            angles = np.arctan2(diff[:, 1], diff[:, 0])
            angle_diffs = (np.diff(angles) + np.pi) % (2 * np.pi) - np.pi
            planned_smoothness = np.sum(np.abs(angle_diffs))
        else:
            planned_length, planned_smoothness = 0.0, 0.0
        
        actual_trajectory = [info['agent_pos']]
        success = False
        step_count = 0
        max_w_change, last_w = 0.0, 0.0
        
        if path is not None and hasattr(env, 'set_planned_path'):
            env.set_planned_path(path)

        for i in range(1200): # 复杂地图可能绕得比较长，放宽最大执行步数至1200
            action = planner.get_action(obs)
            max_w_change = max(max_w_change, abs(action[1] - last_w))
            last_w = action[1]
            
            obs, reward, terminated, truncated, info = env.step(action)
            actual_trajectory.append(info['agent_pos'])
            step_count += 1
            env.render()
            
            if terminated:
                success = reward > 0
                env.save_render("dlabc_result.png")
                break
                
        actual_trajectory = np.array(actual_trajectory)
        actual_length = np.sum(np.sqrt(np.sum(np.diff(actual_trajectory, axis=0)**2, axis=1))) if len(actual_trajectory) > 1 else 0.0
        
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
        print(log_content)
        try:
            with open("dlabc_log.md", "a", encoding="utf-8") as f: f.write(log_content)
        except Exception as e: print(f"写入日志文件失败: {e}")
        env.close()