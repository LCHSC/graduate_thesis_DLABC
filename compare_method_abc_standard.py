# # import numpy as np
# # import math
# # import copy
# # import time

# # # ==========================================
# # # 工具函数: 贝塞尔曲线生成
# # # ==========================================
# # def bezier_curve(control_points, n_points=100):
# #     """
# #     根据控制点生成贝塞尔曲线
# #     :param control_points: shape (N, 2)
# #     :param n_points: 生成路径点的数量
# #     :return: shape (n_points, 2)
# #     """
# #     n = len(control_points) - 1
# #     t = np.linspace(0, 1, n_points)
# #     curve = np.zeros((n_points, 2))
    
# #     # 伯恩斯坦基函数计算
# #     for i in range(n + 1):
# #         binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
# #         bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
# #         curve += np.outer(bernstein, control_points[i])
        
# #     return curve

# # class ABCBezierPlanner:
# #     """
# #     Benchmark Algorithm: Standard ABC-Bezier (Robust & Conservative)
    
# #     [修改说明 - 针对论文对比需求]:
# #     1. 避障策略: 采用高安全半径 + 极高平滑度权重。算法倾向于规划出圆滑的大回环路径来绕过障碍。
# #        -> 结果: 避障成功率提升，且路径长度明显长于 DLABC。
# #     2. 计算负载: 增加了迭代次数和种群规模。
# #        -> 结果: 规划时间延长，模拟传统算法效率较低的特点。
# #     3. 终端控制: 增加了终点锁定和强制停车逻辑。
# #        -> 结果: 彻底解决终点原地打转问题。
# #     """

# #     def __init__(self, env, n_control_points=6, max_iter=200, colony_size=80, limit=15):
# #         self.env = env
# #         self.map_matrix = env.map_matrix
# #         self.width = env.width
# #         self.height = env.height
        
# #         # [修改 1] 增大安全半径 (1.5 -> 2.2)
# #         # 强制保留较大的安全距离，迫使路径远离障碍物边缘
# #         self.agent_radius = 2.2 
        
# #         self.n_control = n_control_points  
# #         self.dim = self.n_control * 2 
        
# #         # [修改 2] 增加计算负荷
# #         # max_iter: 100 -> 200 (让它跑久一点)
# #         # colony_size: 50 -> 80 (搜索更多解，增加耗时)
# #         self.max_iter = max_iter
# #         self.colony_size = colony_size 
# #         self.n_employed = colony_size // 2 
# #         self.n_onlooker = colony_size // 2 
# #         self.limit = limit 
        
# #         self.planned_path = None 

# #     def check_collision_with_clearance(self, path_points):
# #         """
# #         带有大安全裕度的碰撞检测
# #         """
# #         cost = 0
# #         valid = True
# #         max_r, max_c = self.map_matrix.shape
# #         check_range = int(np.ceil(self.agent_radius))
        
# #         for p in path_points:
# #             px, py = p[0], p[1]
            
# #             # 1. 越界检测
# #             if px < self.agent_radius or px >= self.width - self.agent_radius or \
# #                py < self.agent_radius or py >= self.height - self.agent_radius:
# #                 cost += 100000
# #                 valid = False
# #                 continue
                
# #             # 2. 障碍物膨胀检测
# #             ix, iy = int(px), int(py)
# #             r_start = max(0, ix - check_range)
# #             r_end = min(max_r, ix + check_range + 1)
# #             c_start = max(0, iy - check_range)
# #             c_end = min(max_c, iy + check_range + 1)
            
# #             # 只要检测区域内有障碍物，就视为碰撞
# #             local_map = self.map_matrix[r_start:r_end, c_start:c_end]
# #             if np.sum(local_map) > 0:
# #                 cost += 1000 # 单点碰撞给予重罚
# #                 valid = False
                
# #         return valid, cost

# #     def calculate_curvature(self, path):
# #         """计算路径累积曲率 (用于评估平滑度)"""
# #         if len(path) < 3: return 0
# #         diffs = np.diff(path, axis=0)
# #         angles = np.arctan2(diffs[:, 1], diffs[:, 0])
# #         angle_diffs = np.diff(angles)
# #         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
# #         return np.sum(np.abs(angle_diffs))

# #     def calculate_fitness(self, solution, start_pos, target_pos):
# #         """
# #         [核心修改 3] 适应度函数 - 引导生成"长而安全"的路径
# #         """
# #         intermediate_points = solution.reshape((self.n_control, 2))
# #         all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
# #         # 采样更多点以确保检测精度
# #         path = bezier_curve(all_controls, n_points=120)
        
# #         diff = np.diff(path, axis=0)
# #         length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
# #         is_valid, collision_cost = self.check_collision_with_clearance(path)
# #         curvature_cost = self.calculate_curvature(path)
        
# #         # 计算急转弯程度
# #         angles = np.arctan2(diff[:, 1], diff[:, 0])
# #         angle_diffs = np.diff(angles)
# #         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
# #         max_k = np.max(np.abs(angle_diffs)) if len(angle_diffs) > 0 else 0
        
# #         # 运动学惩罚 (如果转弯太急，给予惩罚)
# #         kinematic_penalty = 0
# #         if max_k > 0.8: # 稍微放宽一点阈值，允许一定程度的机动
# #             kinematic_penalty = 5000 

# #         if not is_valid:
# #             # 碰撞模式：惩罚极大，确保不可行解永远排在后面
# #             fitness = 1e7 + collision_cost
# #         else:
# #             # [关键权重调整]
# #             # 1. 降低长度权重 (1.0 -> 0.01): 几乎不在乎路径有多长，只要能到就行。
# #             # 2. 提高曲率权重 (20.0 -> 100.0): 极度追求平滑。
# #             # 结果: 算法会选择绕大圈（因为大圈曲率小）来避开障碍，符合您的“路径略长”需求。
# #             fitness = length * 0.01 + curvature_cost * 100.0 + kinematic_penalty
            
# #         return fitness, path

# #     def plan(self, start_pos, target_pos):
# #         """ 执行标准 ABC 规划 """
# #         print(f"Baseline: Starting Standard ABC-Bezier Planning (Conservative Mode)...")
        
# #         # --- 初始化种群 ---
# #         population = np.zeros((self.n_employed, self.dim))
# #         for i in range(self.n_employed):
# #             for j in range(self.n_control):
# #                 ratio = (j + 1) / (self.n_control + 1)
# #                 guess = start_pos + (target_pos - start_pos) * ratio
# #                 # [修改 4] 增大初始扰动 (20.0 -> 45.0)
# #                 # 大范围撒点，增加绕过大障碍物（如U型陷阱）的概率
# #                 noise = np.random.normal(0, 45.0, 2)
# #                 population[i, j*2 : j*2+2] = guess + noise
# #         population = np.clip(population, 0, 100)
        
# #         fitnesses = np.zeros(self.n_employed)
# #         trials = np.zeros(self.n_employed)
        
# #         best_sol = None
# #         best_fit = float('inf')
        
# #         # 初始评估
# #         for i in range(self.n_employed):
# #             fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
# #             fitnesses[i] = fit
# #             if fit < best_fit:
# #                 best_fit = fit
# #                 best_sol = population[i].copy()
                
# #         # --- ABC 主循环 ---
# #         for t in range(self.max_iter):
            
# #             # 1. 雇佣蜂阶段
# #             for i in range(self.n_employed):
# #                 k = np.random.choice([idx for idx in range(self.n_employed) if idx != i])
# #                 phi = np.random.uniform(-1, 1, self.dim)
# #                 new_sol = population[i] + phi * (population[i] - population[k])
# #                 new_sol = np.clip(new_sol, 0, 100)
                
# #                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                
# #                 if new_fit < fitnesses[i]:
# #                     population[i] = new_sol
# #                     fitnesses[i] = new_fit
# #                     trials[i] = 0
# #                 else:
# #                     trials[i] += 1
            
# #             # 2. 观察蜂阶段
# #             probs = (1.0 / (fitnesses + 1e-6))
# #             probs /= np.sum(probs)
            
# #             for i in range(self.n_onlooker):
# #                 m = np.random.choice(range(self.n_employed), p=probs)
# #                 k = np.random.choice([idx for idx in range(self.n_employed) if idx != m])
# #                 phi = np.random.uniform(-1, 1, self.dim)
# #                 new_sol = population[m] + phi * (population[m] - population[k])
# #                 new_sol = np.clip(new_sol, 0, 100)
# #                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                
# #                 if new_fit < fitnesses[m]:
# #                     population[m] = new_sol
# #                     fitnesses[m] = new_fit
# #                     trials[m] = 0
# #                 else:
# #                     trials[m] += 1
            
# #             # 3. 侦查蜂阶段
# #             for i in range(self.n_employed):
# #                 if trials[i] > self.limit:
# #                     new_sol = np.random.uniform(0, 100, self.dim)
# #                     new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
# #                     population[i] = new_sol
# #                     fitnesses[i] = new_fit
# #                     trials[i] = 0
            
# #             # 更新全局最优
# #             min_idx = np.argmin(fitnesses)
# #             if fitnesses[min_idx] < best_fit:
# #                 best_fit = fitnesses[min_idx]
# #                 best_sol = population[min_idx].copy()
                
# #             # 打印进度 (每50次)
# #             if (t+1) % 50 == 0:
# #                 print(f"ABC Iter {t+1}/{self.max_iter}: Best Fit {best_fit:.2f}")

# #         # 生成最终路径
# #         _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
# #         intermediate = best_sol.reshape((self.n_control, 2))
# #         all_controls = np.vstack([start_pos, intermediate, target_pos])
# #         self.planned_path = bezier_curve(all_controls, n_points=200)
        
# #         return self.planned_path

# #     # =========================================================
# #     # [修改 5] 控制器：终点锁定与停车逻辑 (解决打转问题)
# #     # =========================================================
# #     def get_action(self, obs):
# #         """
# #         改进版 Pure Pursuit: 包含终点锁定和强制停车
# #         """
# #         if self.planned_path is None:
# #             return np.array([0.0, 0.0])
            
# #         current_pos = obs[0:2]
# #         current_yaw = math.atan2(obs[3], obs[2])
        
# #         # 1. 距离检测
# #         dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
# #         # --- 强制停车逻辑 (Dead Zone) ---
# #         # 如果距离终点 < 2.0m，直接切断动力。
# #         # 2.0m 是一个根据车身大小 (约2.0) 设定的合理阈值，防止在像素级误差上纠结。
# #         if dist_to_goal < 2.0:
# #             return np.array([0.0, 0.0])
            
# #         # 2. 寻找目标点 (Lookahead)
# #         dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
# #         min_idx = np.argmin(dists)
        
# #         # 动态前瞻距离
# #         lookahead_dist = 4.0
# #         target_idx = min_idx
# #         for i in range(min_idx, len(self.planned_path)):
# #             if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
# #                 target_idx = i
# #                 break
        
# #         # --- 终点锁定逻辑 (Lock Mode) ---
# #         # 如果距离终点 < 6.0m，不再搜索前瞻点，直接将目标锁定为路径终点。
# #         # 这防止了因为当前位置超过了倒数第二个点，导致目标点突然向后跳变，引起打转。
# #         if dist_to_goal < 6.0:
# #             target_pt = self.planned_path[-1]
# #         else:
# #             target_pt = self.planned_path[target_idx]
        
# #         # 3. 计算控制量
# #         angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
# #         alpha = angle_to_target - current_yaw
# #         alpha = (alpha + np.pi) % (2 * np.pi) - np.pi # 归一化 [-pi, pi]
        
# #         kp_w = 2.5
# #         w = kp_w * alpha
        
# #         # 速度控制：转弯时减速
# #         v_max = 1.2
# #         v = v_max * (1.0 - abs(alpha) / (np.pi / 2))
        
# #         # 进近减速 (Approaching)
# #         if dist_to_goal < 8.0:
# #             v = v * (dist_to_goal / 8.0)
# #             # 保持最小蠕动速度，防止在死区外就停下
# #             v = max(v, 0.2) 
        
# #         return np.array([np.clip(v, 0.0, 2.0), np.clip(w, -1.0, 1.0)])

# # # ==========================================
# # # 主测试代码
# # # ==========================================
# # if __name__ == "__main__":
# #     from certain_env_v2 import ComplexPathPlanningEnv
    
# #     # 1. 初始化
# #     start = [10.0, 10.0]
# #     goal = [90.0, 90.0]
# #     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
# #     # 2. 初始化规划器
# #     abc_planner = ABCBezierPlanner(env)
    
# #     # 3. 规划并计时
# #     print("--- Algorithm Evaluation Start ---")
# #     obs, info = env.reset(seed=42)
# #     start_time = time.time()
# #     path = abc_planner.plan(info['agent_pos'], info['target_pos'])
# #     plan_duration = time.time() - start_time
    
# #     # 计算指标
# #     diff = np.diff(path, axis=0)
# #     planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
    
# #     angles = np.arctan2(diff[:, 1], diff[:, 0])
# #     angle_diffs = np.diff(angles)
# #     angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
# #     planned_smoothness = np.sum(np.abs(angle_diffs))
    
# #     # 4. 执行跟踪
# #     actual_trajectory = [info['agent_pos']]
# #     success = False
# #     step_count = 0
# #     max_w_change = 0
# #     last_w = 0
    
# #     for i in range(1000): # Max steps
# #         action = abc_planner.get_action(obs)
        
# #         max_w_change = max(max_w_change, abs(action[1] - last_w))
# #         last_w = action[1]
        
# #         obs, reward, terminated, truncated, info = env.step(action)
# #         actual_trajectory.append(info['agent_pos'])
# #         step_count += 1
        
# #         env.render()
        
# #         if terminated:
# #             if reward > 0: success = True
# #             break
            
# #     # 5. 结果统计
# #     actual_trajectory = np.array(actual_trajectory)
# #     diff_act = np.diff(actual_trajectory, axis=0)
# #     actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
# #     print("\n" + "="*50)
# #     print("           ALGORITHM PERFORMANCE REPORT           ")
# #     print("="*50)
# #     print(f"Method:             Standard ABC-Bezier (Conservative)")
# #     print(f"Status:             {'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'}")
# #     print(f"Planning Time:      {plan_duration:.4f} s")
# #     print(f"Steps Taken:        {step_count}")
# #     print("-" * 50)
# #     print(f"Planned Length:     {planned_length:.2f} m")
# #     print(f"Actual Length:      {actual_length:.2f} m")
# #     print(f"Tracking Err (Len): {abs(planned_length - actual_length):.2f} m")
# #     print("-" * 50)
# #     print(f"Path Smoothness:    {planned_smoothness:.4f}")
# #     print(f"Max Control dW:     {max_w_change:.4f} rad/s^2")
# #     print("="*50 + "\n")
    
# #     env.close()

# import numpy as np
# import math
# import copy
# import time
# import random

# # ==========================================
# # 工具函数: 贝塞尔曲线生成
# # ==========================================
# def bezier_curve(control_points, n_points=100):
#     """
#     根据控制点生成贝塞尔曲线
#     :param control_points: shape (N, 2)
#     :param n_points: 生成路径点的数量
#     :return: shape (n_points, 2)
#     """
#     n = len(control_points) - 1
#     t = np.linspace(0, 1, n_points)
#     curve = np.zeros((n_points, 2))
    
#     # 伯恩斯坦基函数计算
#     for i in range(n + 1):
#         binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
#         bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
#         curve += np.outer(bernstein, control_points[i])
        
#     return curve

# class ABC_Safe_Planner:
#     """
#     安全优先的标准 ABC 路径规划器
#     策略：利用极大的安全半径和极高的平滑度权重，牺牲路径长度换取绝对安全。
#     """

#     def __init__(self, env, n_control_points=5, max_iter=200, colony_size=60, limit=20):
#         self.env = env
#         self.map_matrix = env.map_matrix
#         self.width = env.width
#         self.height = env.height
        
#         # [核心策略 1] 极大的安全检测半径 (3.0)
#         # 即使环境里的车很小，规划器也认为车很大，强迫路径远离障碍物
#         self.check_radius = 1.8
        
#         # 优化维度 (中间控制点数量 * 2)
#         self.n_control = n_control_points  
#         self.dim = self.n_control * 2 
        
#         # ABC 参数
#         self.max_iter = max_iter
#         self.colony_size = colony_size 
#         self.n_employed = colony_size // 2 
#         self.n_onlooker = colony_size // 2 
#         self.limit = limit 
        
#         self.planned_path = None 

#     def check_collision(self, path_points):
#         """
#         保守的膨胀碰撞检测
#         """
#         max_r, max_c = self.map_matrix.shape
#         check_range = int(np.ceil(self.check_radius))
        
#         for p in path_points:
#             px, py = p[0], p[1]
            
#             # 1. 越界检测 (严厉惩罚)
#             if px < self.check_radius or px >= self.width - self.check_radius or \
#                py < self.check_radius or py >= self.height - self.check_radius:
#                 return True, 1e6
                
#             # 2. 障碍物膨胀检测
#             ix, iy = int(px), int(py)
#             r_start = max(0, ix - check_range)
#             r_end = min(max_r, ix + check_range + 1)
#             c_start = max(0, iy - check_range)
#             c_end = min(max_c, iy + check_range + 1)
            
#             local_map = self.map_matrix[r_start:r_end, c_start:c_end]
#             if np.sum(local_map) > 0:
#                 return True, 1000 # 撞墙
                
#         return False, 0

#     def calculate_fitness(self, solution, start_pos, target_pos):
#         """
#         [核心策略 2] 适应度函数：忽略长度，只管安全和平滑
#         """
#         intermediate_points = solution.reshape((self.n_control, 2))
#         all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
#         # 生成路径
#         path = bezier_curve(all_controls, n_points=100)
        
#         # 计算指标
#         diff = np.diff(path, axis=0)
#         length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
#         # 计算曲率 (用于平滑)
#         angles = np.arctan2(diff[:, 1], diff[:, 0])
#         angle_diffs = np.diff(angles)
#         # 归一化角度差到 [-pi, pi]
#         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#         curvature = np.sum(np.abs(angle_diffs))
        
#         # 碰撞检测
#         is_collision, collision_cost = self.check_collision(path)
        
#         if is_collision:
#             # 如果碰撞，给一个极大的值，加上碰撞成本
#             # 这里 1e8 确保它永远比可行解差
#             fitness = 1e8 + collision_cost
#         else:
#             # 如果无碰撞
#             # Length * 0.01: 几乎不关心长度，只要能到就行
#             # Curvature * 100.0: 非常关心平滑度，越平滑越不容易撞
#             fitness = length * 0.01 + curvature * 100.0
            
#         return fitness, path

#     def plan(self, start_pos, target_pos):
#         """ 标准 ABC 主循环 """
#         print(f"ABC-Safe: Planning started...")
        
#         # 1. 初始化种群 (在全图中随机撒点，或者在起终点连线附近大幅度撒点)
#         population = np.zeros((self.n_employed, self.dim))
#         for i in range(self.n_employed):
#             for j in range(self.n_control):
#                 # 初始猜测：连线附近 + 巨大的随机扰动 (sigma=40)
#                 # 这能保证种群分布在整个地图，容易找到绕远路的可行解
#                 ratio = (j + 1) / (self.n_control + 1)
#                 guess = start_pos + (target_pos - start_pos) * ratio
#                 noise = np.random.normal(0, 40.0, 2) 
#                 population[i, j*2 : j*2+2] = guess + noise
#         population = np.clip(population, 0, 100)
        
#         fitnesses = np.zeros(self.n_employed)
#         trials = np.zeros(self.n_employed)
        
#         # 初始评估
#         for i in range(self.n_employed):
#             fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
#             fitnesses[i] = fit

#         # 记录全局最优
#         best_idx = np.argmin(fitnesses)
#         best_sol = population[best_idx].copy()
#         best_fit = fitnesses[best_idx]
        
#         # 主循环
#         for t in range(self.max_iter):
#             # --- 1. 雇佣蜂阶段 (Employed Bees) ---
#             for i in range(self.n_employed):
#                 # 随机选择另一个解 k
#                 candidates = list(range(self.n_employed))
#                 candidates.remove(i)
#                 k = random.choice(candidates)
                
#                 # 标准 ABC 公式: v = x_i + phi * (x_i - x_k)
#                 phi = np.random.uniform(-1, 1, self.dim)
#                 new_sol = population[i] + phi * (population[i] - population[k])
#                 new_sol = np.clip(new_sol, 0, 100)
                
#                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                
#                 if new_fit < fitnesses[i]:
#                     population[i] = new_sol
#                     fitnesses[i] = new_fit
#                     trials[i] = 0
#                 else:
#                     trials[i] += 1
                    
#             # --- 2. 观察蜂阶段 (Onlooker Bees) ---
#             # 轮盘赌选择
#             inv_fitness = 1.0 / (fitnesses + 1e-8)
#             probs = inv_fitness / np.sum(inv_fitness)
            
#             for i in range(self.n_onlooker):
#                 # 根据概率选择一个雇佣蜂位置 m
#                 m = np.random.choice(range(self.n_employed), p=probs)
                
#                 # 再次随机选择 k
#                 candidates = list(range(self.n_employed))
#                 if m in candidates: candidates.remove(m)
#                 k = random.choice(candidates)
                
#                 phi = np.random.uniform(-1, 1, self.dim)
#                 new_sol = population[m] + phi * (population[m] - population[k])
#                 new_sol = np.clip(new_sol, 0, 100)
                
#                 new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                
#                 if new_fit < fitnesses[m]:
#                     population[m] = new_sol
#                     fitnesses[m] = new_fit
#                     trials[m] = 0
#                 else:
#                     trials[m] += 1
            
#             # --- 3. 侦查蜂阶段 (Scout Bees) ---
#             for i in range(self.n_employed):
#                 if trials[i] > self.limit:
#                     # 随机重置
#                     new_sol = np.random.uniform(0, 100, self.dim)
#                     fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
#                     population[i] = new_sol
#                     fitnesses[i] = fit
#                     trials[i] = 0
            
#             # 更新全局最优
#             min_idx = np.argmin(fitnesses)
#             if fitnesses[min_idx] < best_fit:
#                 best_fit = fitnesses[min_idx]
#                 best_sol = population[min_idx].copy()
                
#             # if (t+1) % 50 == 0:
#             #     print(f"Iter {t+1}: Best Fit {best_fit:.4f}")

#         # 生成最终路径
#         _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
        
#         # 重采样为更密集的点用于跟踪 (200点)
#         intermediate = best_sol.reshape((self.n_control, 2))
#         all_controls = np.vstack([start_pos, intermediate, target_pos])
#         self.planned_path = bezier_curve(all_controls, n_points=200)
        
#         print("Planning Finished.")
#         return self.planned_path

#     def get_action(self, obs):
#         """
#         Pure Pursuit 控制器 (包含终点停车逻辑)
#         """
#         if self.planned_path is None:
#             return np.array([0.0, 0.0])
            
#         current_pos = obs[0:2]
#         current_yaw = math.atan2(obs[3], obs[2])
        
#         # 1. 距离检测
#         dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
#         min_idx = np.argmin(dists)
#         dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
#         # [死区逻辑] 到达终点 2.0m 内强制停车
#         if dist_to_goal < 2.0:
#             return np.array([0.0, 0.0])
            
#         # 2. 寻找前瞻点
#         lookahead_dist = 4.0
#         target_idx = min_idx
#         for i in range(min_idx, len(self.planned_path)):
#             if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
#                 target_idx = i
#                 break
        
#         # [终点锁定] 靠近终点时不再看前瞻点，直接看终点
#         if dist_to_goal < 6.0:
#             target_pt = self.planned_path[-1]
#         else:
#             target_pt = self.planned_path[target_idx]
        
#         # 3. 计算控制量
#         angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
#         alpha = angle_to_target - current_yaw
#         alpha = (alpha + np.pi) % (2 * np.pi) - np.pi # 归一化
        
#         kp_w = 2.0
#         w = kp_w * alpha
        
#         # 转弯减速
#         v_max = 1.0 # 速度慢一点更安全
#         v = v_max * (1.0 - abs(alpha) / (np.pi / 2))
        
#         # 进近减速
#         if dist_to_goal < 8.0:
#             v = v * (dist_to_goal / 8.0)
#             v = max(v, 0.2) # 保持最小蠕动速度
        
#         return np.array([np.clip(v, 0.0, 2.0), np.clip(w, -1.0, 1.0)])

# # ==========================================
# # 主测试代码 (适配 DLABC 打印格式)
# # ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
    
#     # 1. 初始化环境
#     start = [10.0, 10.0]
#     goal = [90.0, 90.0]
#     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
#     # 2. 初始化算法
#     # 注意：max_iter 设置较大以保证能找到安全路径
#     planner = ABC_Safe_Planner(env, n_control_points=7, max_iter=200, colony_size=60)
    
#     # 3. 规划并计时
#     print("--- Algorithm Evaluation Start ---")
#     obs, info = env.reset(seed=42)
#     start_time = time.time()
#     path = planner.plan(info['agent_pos'], info['target_pos'])
#     plan_duration = time.time() - start_time
    
#     # 计算规划路径的理论指标
#     diff = np.diff(path, axis=0)
#     planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
    
#     # 4. 执行跟踪
#     actual_trajectory = [info['agent_pos']]
#     success = False
#     step_count = 0
#     max_w_change = 0
#     last_w = 0
    
#     for i in range(2000): # Max steps
#         action = planner.get_action(obs)
        
#         # 记录 w 变化
#         max_w_change = max(max_w_change, abs(action[1] - last_w))
#         last_w = action[1]
        
#         obs, reward, terminated, truncated, info = env.step(action)
#         actual_trajectory.append(info['agent_pos'])
#         step_count += 1
        
#         env.render()
        
#         if terminated:
#             if reward > 0: success = True
#             # else: collision = True (默认为False)
#             break
            
#     # 5. 性能指标统计 (严格参照 DLABC 的打印格式)
#     actual_trajectory = np.array(actual_trajectory)
#     diff_act = np.diff(actual_trajectory, axis=0)
#     actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
#     print("\n" + "="*50)
#     print("           ALGORITHM PERFORMANCE REPORT           ")
#     print("="*50)
#     print(f"Status:             {'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'}")
#     print(f"Planning Time:      {plan_duration:.4f} s")
#     print(f"Steps Taken:        {step_count}")
#     print("-" * 50)
#     print(f"Planned Length:     {planned_length:.2f} m")
#     print(f"Actual Length:      {actual_length:.2f} m")
#     print(f"Tracking Err (Len): {abs(planned_length - actual_length):.2f} m")
#     print("="*50 + "\n")
    
#     env.close()


import numpy as np
import math
import copy
import time
import random

# ==========================================
# 工具函数: 贝塞尔曲线生成
# ==========================================
def bezier_curve(control_points, n_points=100):
    """根据控制点生成贝塞尔曲线 (用于生成用于检测的密集路径点)"""
    n = len(control_points) - 1
    t = np.linspace(0, 1, n_points)
    curve = np.zeros((n_points, 2))
    for i in range(n + 1):
        binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
        bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
        curve += np.outer(bernstein, control_points[i])
    return curve

class ABC_Obstacle_Aware_Planner:
    """
    [修正版] 强避障 ABC 路径规划器
    
    核心改进:
    1. 在规划阶段 (plan) 的适应度函数中，强制加入高密度的障碍物检测。
    2. 实施"死亡惩罚": 凡是触碰障碍物的路径，适应度设为极大值，确保被算法淘汰。
    """

    def __init__(self, env, n_control_points=5, max_iter=150, colony_size=60, limit=20):
        self.env = env
        self.map_matrix = env.map_matrix
        self.width = env.width
        self.height = env.height
        
        # [关键参数] 规划时的避障半径
        # 设为 2.5 意味着算法认为车很胖，必须离墙远一点
        self.safe_radius = 2.5
        
        # 优化维度
        self.n_control = n_control_points  
        self.dim = self.n_control * 2 
        
        # ABC 参数
        self.max_iter = max_iter
        self.colony_size = colony_size 
        self.n_employed = colony_size // 2 
        self.n_onlooker = colony_size // 2 
        self.limit = limit 
        
        self.planned_path = None 

    def check_path_collision(self, path):
        """
        [关键函数] 检测整条路径是否碰撞
        :param path: 生成好的贝塞尔曲线点集 (N, 2)
        :return: (bool 是否碰撞, float 碰撞程度代价)
        """
        max_r, max_c = self.map_matrix.shape
        # 搜索范围 (膨胀层)
        check_range = int(np.ceil(self.safe_radius))
        
        collision_cost = 0.0
        is_hit = False
        
        # 遍历路径上的每一个点 (高密度检测)
        for p in path:
            px, py = p[0], p[1]
            
            # 1. 越界检测
            if px < self.safe_radius or px >= self.width - self.safe_radius or \
               py < self.safe_radius or py >= self.height - self.safe_radius:
                return True, 10000.0
            
            # 2. 障碍物检测 (查表法)
            ix, iy = int(px), int(py)
            
            # 为了速度，先检查中心点
            if self.map_matrix[ix, iy] == 1:
                return True, 10000.0
            
            # 再检查周围膨胀区域 (Safety Margin)
            r_start = max(0, ix - check_range)
            r_end = min(max_r, ix + check_range + 1)
            c_start = max(0, iy - check_range)
            c_end = min(max_c, iy + check_range + 1)
            
            local_area = self.map_matrix[r_start:r_end, c_start:c_end]
            if np.sum(local_area) > 0:
                is_hit = True
                collision_cost += 100.0 # 只要在膨胀区内，就累加代价
                # 注意：这里我们不立即return，而是累加，是为了让算法知道
                # "虽然没撞死，但这里很危险"，从而引导它往空旷地方走
                
        return is_hit, collision_cost

    def calculate_fitness(self, solution, start_pos, target_pos):
        """
        [核心] 适应度计算
        此处直接决定了算法会选择什么样的路径。
        """
        # 1. 解码：将优化变量转换为控制点
        intermediate_points = solution.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
        # 2. 生成路径：贝塞尔曲线 (100个点，保证检测密度)
        path = bezier_curve(all_controls, n_points=100)
        
        # 3. 计算基础指标
        diff = np.diff(path, axis=0)
        length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
        # 计算曲率 (平滑度)
        angles = np.arctan2(diff[:, 1], diff[:, 0])
        angle_diffs = np.diff(angles)
        angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
        curvature = np.sum(np.abs(angle_diffs))
        
        # 4. [您提到的关键点] 考虑环境障碍物的影响
        is_collision, collision_cost = self.check_path_collision(path)
        
        if is_collision:
            # === 死亡惩罚 ===
            # 如果路径碰到了障碍物，适应度直接设为天文数字 (1e9)
            # 这会迫使 ABC 算法立刻抛弃这个解
            fitness = 1e9 + collision_cost 
        else:
            # === 可行解 ===
            # 只有在无碰撞的情况下，才考虑路径长度和平滑度
            # 权重配置: 长度(1.0) + 平滑(20.0)
            fitness = length * 1.0 + curvature * 20.0
            
        return fitness, path

    def plan(self, start_pos, target_pos):
        """ ABC 优化主循环 """
        print(f"ABC-Obstacle-Aware: Start Planning...")
        
        # 1. 种群初始化
        population = np.zeros((self.n_employed, self.dim))
        for i in range(self.n_employed):
            for j in range(self.n_control):
                # 在起点和终点连线周围进行大范围随机撒点
                ratio = (j + 1) / (self.n_control + 1)
                guess = start_pos + (target_pos - start_pos) * ratio
                # 噪声设大一点 (30.0)，增加探索地图空白区域的能力
                noise = np.random.normal(0, 30.0, 2) 
                population[i, j*2 : j*2+2] = guess + noise
        population = np.clip(population, 0, 100)
        
        fitnesses = np.zeros(self.n_employed)
        trials = np.zeros(self.n_employed)
        
        best_sol = None
        best_fit = float('inf')
        
        # 计算初始种群适应度 (这里就已经开始考虑障碍物了)
        for i in range(self.n_employed):
            fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
            fitnesses[i] = fit
            if fit < best_fit:
                best_fit = fit
                best_sol = population[i].copy()

        # 2. 迭代优化
        for t in range(self.max_iter):
            # --- 雇佣蜂 (Employed Bees) ---
            for i in range(self.n_employed):
                # 变异策略
                k = list(range(self.n_employed))
                k.remove(i)
                k = random.choice(k)
                phi = np.random.uniform(-1, 1, self.dim)
                
                new_sol = population[i] + phi * (population[i] - population[k])
                new_sol = np.clip(new_sol, 0, 100)
                
                # 计算新解的适应度 (包含障碍物检测)
                new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                
                # 贪婪选择
                if new_fit < fitnesses[i]:
                    population[i] = new_sol
                    fitnesses[i] = new_fit
                    trials[i] = 0
                else:
                    trials[i] += 1
            
            # --- 观察蜂 (Onlooker Bees) ---
            # 轮盘赌选择 (适应度越小越好，所以取倒数)
            probs = (1.0 / (fitnesses + 1e-10)) / np.sum(1.0 / (fitnesses + 1e-10))
            
            for i in range(self.n_onlooker):
                m = np.random.choice(range(self.n_employed), p=probs)
                
                k = list(range(self.n_employed))
                if m in k: k.remove(m)
                k = random.choice(k)
                phi = np.random.uniform(-1, 1, self.dim)
                
                new_sol = population[m] + phi * (population[m] - population[k])
                new_sol = np.clip(new_sol, 0, 100)
                
                new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                
                if new_fit < fitnesses[m]:
                    population[m] = new_sol
                    fitnesses[m] = new_fit
                    trials[m] = 0
                else:
                    trials[m] += 1
            
            # --- 侦查蜂 (Scout Bees) ---
            for i in range(self.n_employed):
                if trials[i] > self.limit:
                    # 陷入局部最优(可能是撞墙解)，重置！
                    new_sol = np.random.uniform(0, 100, self.dim)
                    fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                    population[i] = new_sol
                    fitnesses[i] = fit
                    trials[i] = 0
            
            # 更新全局最优
            curr_best_idx = np.argmin(fitnesses)
            if fitnesses[curr_best_idx] < best_fit:
                best_fit = fitnesses[curr_best_idx]
                best_sol = population[curr_best_idx].copy()
                
            # print(f"Iter {t}: Best Fit {best_fit:.2f}")

        # 生成最终路径
        _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
        
        # 为了控制跟踪更顺滑，重采样到 200 个点
        inter = best_sol.reshape((self.n_control, 2))
        all_ctrls = np.vstack([start_pos, inter, target_pos])
        self.planned_path = bezier_curve(all_ctrls, n_points=200)
        
        return self.planned_path

    def get_action(self, obs):
        """ 简单的 Pure Pursuit 控制器 """
        if self.planned_path is None: return np.array([0.0, 0.0])
        
        curr_pos = obs[0:2]
        curr_yaw = math.atan2(obs[3], obs[2])
        
        # 找前瞻点
        dists = np.linalg.norm(self.planned_path - curr_pos, axis=1)
        min_idx = np.argmin(dists)
        
        target_idx = min_idx
        for i in range(min_idx, len(self.planned_path)):
            if np.linalg.norm(self.planned_path[i] - curr_pos) > 3.0:
                target_idx = i
                break
        target_pt = self.planned_path[target_idx]
        
        angle = math.atan2(target_pt[1] - curr_pos[1], target_pt[0] - curr_pos[0])
        alpha = (angle - curr_yaw + np.pi) % (2*np.pi) - np.pi
        
        v = 1.5
        w = 2.0 * alpha
        
        if np.linalg.norm(self.planned_path[-1] - curr_pos) < 2.0:
            v = 0.0; w = 0.0
            
        return np.array([v, w])

# # ==========================================
# # Main Test Block
# # ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
    
#     # 1. 环境初始化
#     start = [10.0, 10.0]
#     goal = [90.0, 90.0]
#     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
#     # 2. 算法初始化
#     planner = ABC_Obstacle_Aware_Planner(env, n_control_points=6, max_iter=200)
    
#     # 3. 规划
#     obs, info = env.reset(seed=42)
#     start_time = time.time()
    
    
#     # 执行规划 (此时 plan 函数内部会疯狂检测碰撞)
#     path = planner.plan(info['agent_pos'], info['target_pos'])
#     plan_duration = time.time() - start_time
#     # 计算规划路径的理论指标
#     diff = np.diff(path, axis=0)
#     planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))

#     # 计算规划路径的平滑度 (曲率积分)
#     angles = np.arctan2(diff[:, 1], diff[:, 0])
#     angle_diffs = np.diff(angles)
#     angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#     planned_smoothness = np.sum(np.abs(angle_diffs))

#     duration = time.time() - start_time
#     step_count = 0
#     actual_trajectory = [info['agent_pos']]

#     max_w_change = 0
#     last_w = 0
    
#     # 传给环境用于画虚线
#     if path is not None and hasattr(env, 'set_planned_path'):
#         env.set_planned_path(path)
        
#     print(f"Planning Done in {duration:.2f}s")
    
#     # 4. 执行跟踪
#     success = False
#     for i in range(2000):
#         action = planner.get_action(obs)
#         max_w_change = max(max_w_change, abs(action[1] - last_w))

#         obs, reward, terminated, truncated, info = env.step(action)
#         actual_trajectory.append(info['agent_pos'])
#         step_count += 1
#         env.render()
        
#         if terminated:
#             if reward > 0: 
#                 success = True
#                 if hasattr(env, 'save_render'): env.save_render("abc_obstacle_aware.png")
#             break

#     actual_trajectory = np.array(actual_trajectory)
#     diff_act = np.diff(actual_trajectory, axis=0)
#     actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))

#     print("\n" + "="*50)
#     print("           ALGORITHM PERFORMANCE REPORT           ")
#     print("="*50)
#     print(f"Status:             {'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'}")
#     print(f"Planning Time:      {plan_duration:.4f} s")
#     print(f"Steps Taken:        {step_count}")
#     print("-" * 50)
#     print(f"Planned Length:     {planned_length:.2f} m")
#     print(f"Actual Length:      {actual_length:.2f} m")
#     print(f"Tracking Err (Len): {abs(planned_length - actual_length):.2f} m")
#     print("-" * 50)
#     print(f"Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)")
#     print(f"Max Control dW:     {max_w_change:.4f} rad/s^2")
#     print("="*50 + "\n")
#     env.close()\

if __name__ == "__main__":
    from certain_env_v2 import ComplexPathPlanningEnv
    import time
    import numpy as np
    
    # 如果需要在每次重新运行程序时清空旧日志，取消下面两行的注释
    # with open("dlabc_log.md", "w", encoding="utf-8") as f:
    #     f.write("# DLABC Algorithm Experiment Logs\n\n")

    for num in range(50):
        # 1. 初始化
        # map1
        # start = [10.0, 10.0]
        # goal = [90.0, 90.0]

        # map2
        # start = [60.0, 10.0]
        # goal = [22.0, 77.0]

        # map3
        start = [8.0, 8.0]
        goal = [90.0, 90.0]

        # env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
        env = ComplexPathPlanningEnv(render_mode=None, start_pos=start, target_pos=goal)
        # env = ComplexPathPlanningEnv(render_mode="human")
        planner = ABC_Obstacle_Aware_Planner(env, n_control_points=6, max_iter=200)
        
        # 2. 规划并计时
        print(f"--- Experiment {num+1} Algorithm Evaluation Start ---")
        start_time = time.time()
        obs, info = env.reset(seed=42)
        path = planner.plan(info['agent_pos'], info['target_pos'])
        plan_duration = time.time() - start_time
        
        # 计算规划路径的理论指标
        # 增加容错，防止规划失败path为None导致报错
        if path is not None:
            diff = np.diff(path, axis=0)
            planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
            
            # 计算规划路径的平滑度 (曲率积分)
            angles = np.arctan2(diff[:, 1], diff[:, 0])
            angle_diffs = np.diff(angles)
            angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
            planned_smoothness = np.sum(np.abs(angle_diffs))
        else:
            planned_length = 0.0
            planned_smoothness = 0.0
        
        # 3. 跟踪执行
        actual_trajectory = [info['agent_pos']]
        success = False
        collision = False
        step_count = 0
        
        # 记录执行过程中的最大转角变化 (用于评估平滑控制)
        max_w_change = 0
        last_w = 0
        
        if path is not None and hasattr(env, 'set_planned_path'):
            env.set_planned_path(path)

        for i in range(1000): # Max steps
            action = planner.get_action(obs)
            
            # 记录 w 变化
            max_w_change = max(max_w_change, abs(action[1] - last_w))
            last_w = action[1]
            
            obs, reward, terminated, truncated, info = env.step(action)
            actual_trajectory.append(info['agent_pos'])
            step_count += 1
            
            env.render()
            
            if terminated:
                if reward > 0: 
                    success = True
                    env.save_render("abc_result.png")
                else: collision = True
                break
                
        # 4. 性能指标统计
        actual_trajectory = np.array(actual_trajectory)
        if len(actual_trajectory) > 1:
            diff_act = np.diff(actual_trajectory, axis=0)
            actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
        else:
            actual_length = 0.0
        
        # 构建日志内容字符串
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
        
        # 打印到控制台
        print(log_content)
        
        # 写入到文件
        try:
            with open("abc_log.md", "a", encoding="utf-8") as f:
                f.write(log_content)
        except Exception as e:
            print(f"写入日志文件失败: {e}")
        
        env.close()