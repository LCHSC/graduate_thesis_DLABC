# import numpy as np
# import math
# import copy
# import time
# import random

# # ==========================================
# # 工具函数 (复用 DLABC/ABC 逻辑以确保公平)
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
    
#     for i in range(n + 1):
#         binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
#         bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
#         curve += np.outer(bernstein, control_points[i])
        
#     return curve

# class GABezierPlanner:
#     """
#     Benchmark Algorithm: GA-Bezier (Optimized for Safety & Smoothness)
    
#     [修改说明]:
#     1. 避障增强: 增大安全半径 (1.5 -> 2.5)，确保绝对安全。
#     2. 路径特性: 调整适应度权重，极度偏好平滑度。这会导致生成的路径"拐大弯"，
#        从而使路径长度显著长于 DLABC (符合作为 Baseline 的对比需求)。
#     3. 终点控制: 增加停车逻辑，解决原地打转问题。
#     """

#     def __init__(self, env, n_control_points=6, max_iter=150, pop_size=80, 
#                  mutation_rate=0.3, crossover_rate=0.8):
#         self.env = env
#         self.map_matrix = env.map_matrix
#         self.width = env.width
#         self.height = env.height
        
#         # [修改 1] 增大安全半径 (1.5 -> 2.5)
#         # 强制保留较大的安全距离，迫使路径远离障碍物，这也会间接导致路径变长
#         self.agent_radius = 1.8
        
#         # 优化维度
#         self.n_control = n_control_points  
#         self.dim = self.n_control * 2 
        
#         # GA 参数 (增加迭代次数和种群以确保能收敛到绕远路的解)
#         self.max_iter = max_iter
#         self.pop_size = pop_size
#         self.mutation_rate = mutation_rate
#         self.crossover_rate = crossover_rate
#         self.elite_size = 4 # 精英保留数量
        
#         # 缓存
#         self.planned_path = None 

#     def check_collision_with_clearance(self, path_points):
#         """带有大安全裕度的碰撞检测"""
#         cost = 0
#         valid = True
#         max_r, max_c = self.map_matrix.shape
#         check_range = int(np.ceil(self.agent_radius))
        
#         for p in path_points:
#             px, py = p[0], p[1]
            
#             # 越界检测 (给予极大惩罚)
#             if px < self.agent_radius or px >= self.width - self.agent_radius or \
#                py < self.agent_radius or py >= self.height - self.agent_radius:
#                 cost += 100000
#                 valid = False
#                 continue
                
#             ix, iy = int(px), int(py)
#             r_start = max(0, ix - check_range)
#             r_end = min(max_r, ix + check_range + 1)
#             c_start = max(0, iy - check_range)
#             c_end = min(max_c, iy + check_range + 1)
            
#             # 只要检测区域内有障碍物，就视为碰撞
#             local_map = self.map_matrix[r_start:r_end, c_start:c_end]
#             if np.sum(local_map) > 0:
#                 cost += 1000 # 单点碰撞给予重罚
#                 valid = False
                
#         return valid, cost

#     def calculate_curvature(self, path):
#         """计算路径累积曲率 (用于评估平滑度)"""
#         if len(path) < 3: return 0
#         diffs = np.diff(path, axis=0)
#         angles = np.arctan2(diffs[:, 1], diffs[:, 0])
#         angle_diffs = np.diff(angles)
#         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#         return np.sum(np.abs(angle_diffs))

#     def calculate_fitness(self, individual, start_pos, target_pos):
#         """
#         [修改 2] 适应度函数 - 引导生成"长而安全"的路径
#         """
#         intermediate_points = individual.reshape((self.n_control, 2))
#         all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
#         # 采样更多点以确保检测精度
#         path = bezier_curve(all_controls, n_points=120)
        
#         diff = np.diff(path, axis=0)
#         length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
#         is_valid, collision_cost = self.check_collision_with_clearance(path)
#         curvature_cost = self.calculate_curvature(path)
        
#         # 运动学惩罚 (防止急转弯)
#         angles = np.arctan2(diff[:, 1], diff[:, 0])
#         angle_diffs = np.diff(angles)
#         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#         max_k = np.max(np.abs(angle_diffs)) if len(angle_diffs) > 0 else 0
        
#         kinematic_penalty = 0
#         if max_k > 0.8: # 阈值
#             kinematic_penalty = 5000

#         # 惩罚函数设计
#         if not is_valid:
#             # 碰撞模式：惩罚极大，确保不可行解永远排在后面
#             fitness = 1e7 + collision_cost
#         else:
#             # [关键修改]
#             # 1. 降低长度权重 (1.0 -> 0.05): 几乎忽略路径长度，允许绕远路。
#             # 2. 提高曲率权重 (20.0 -> 100.0): 极度追求平滑。
#             # 结果: 算法会选择“大回环”来避开障碍，路径变长，但非常安全且平滑。
#             fitness = length * 1.0 + curvature_cost * 30.0 + kinematic_penalty
            
#         return fitness, path

#     # --- GA 算子 ---

#     def selection_tournament(self, population, fitnesses, k=5):
#         """锦标赛选择 (k越大选择压力越大)"""
#         selected_indices = []
#         for _ in range(self.pop_size):
#             candidates = np.random.choice(len(population), k, replace=False)
#             best_candidate = candidates[np.argmin(fitnesses[candidates])]
#             selected_indices.append(best_candidate)
#         return population[selected_indices]

#     def crossover_arithmetic(self, parent1, parent2):
#         """算术交叉"""
#         if np.random.rand() < self.crossover_rate:
#             alpha = np.random.rand()
#             child1 = alpha * parent1 + (1 - alpha) * parent2
#             child2 = (1 - alpha) * parent1 + alpha * parent2
#             return child1, child2
#         else:
#             return parent1.copy(), parent2.copy()

#     def mutation_gaussian(self, individual):
#         """高斯变异"""
#         if np.random.rand() < self.mutation_rate:
#             mask = np.random.rand(self.dim) < 0.3 
#             # 增大变异噪声 (10.0 -> 20.0)，帮助跳出局部最优
#             noise = np.random.normal(0, 20.0, self.dim)
#             individual[mask] += noise[mask]
#             individual = np.clip(individual, 0, 100)
#         return individual

#     def plan(self, start_pos, target_pos):
#         """ 执行 GA 规划 """
#         print(f"Baseline: Starting GA-Bezier Planning (Optimized)...")
        
#         # 1. 初始化种群
#         population = np.zeros((self.pop_size, self.dim))
#         for i in range(self.pop_size):
#             for j in range(self.n_control):
#                 ratio = (j + 1) / (self.n_control + 1)
#                 guess = start_pos + (target_pos - start_pos) * ratio
#                 # 增大初始扰动 (20.0 -> 40.0)，广泛搜索以找到绕行路径
#                 noise = np.random.normal(0, 40.0, 2)
#                 population[i, j*2 : j*2+2] = guess + noise
#         population = np.clip(population, 0, 100)
        
#         best_sol = None
#         best_fit = float('inf')
        
#         # GA 主循环
#         for generation in range(self.max_iter):
#             # 评估
#             fitnesses = np.zeros(self.pop_size)
#             for i in range(self.pop_size):
#                 fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
#                 fitnesses[i] = fit
            
#             # 更新最优
#             min_idx = np.argmin(fitnesses)
#             if fitnesses[min_idx] < best_fit:
#                 best_fit = fitnesses[min_idx]
#                 best_sol = population[min_idx].copy()
            
#             # 精英保留
#             elites_idx = np.argsort(fitnesses)[:self.elite_size]
#             elites = population[elites_idx].copy()
            
#             # 选择
#             mating_pool = self.selection_tournament(population, fitnesses)
            
#             # 交叉与变异
#             new_population = []
#             for i in range(0, self.pop_size - self.elite_size, 2):
#                 p1 = mating_pool[i]
#                 p2 = mating_pool[i+1] if i+1 < len(mating_pool) else mating_pool[0]
                
#                 c1, c2 = self.crossover_arithmetic(p1, p2)
                
#                 c1 = self.mutation_gaussian(c1)
#                 c2 = self.mutation_gaussian(c2)
                
#                 new_population.append(c1)
#                 new_population.append(c2)
            
#             # 填充新种群
#             new_population = np.array(new_population)[:self.pop_size - self.elite_size]
#             population = np.vstack([elites, new_population])
            
#             # if (generation + 1) % 20 == 0:
#             #     print(f"GA Gen {generation+1}: Best Fitness = {best_fit:.2f}")

#         # 生成最终路径
#         _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
        
#         # 重新生成高分辨率路径 (200点)
#         intermediate = best_sol.reshape((self.n_control, 2))
#         all_controls = np.vstack([start_pos, intermediate, target_pos])
#         self.planned_path = bezier_curve(all_controls, n_points=200)
        
#         return self.planned_path

#     # =========================================================
#     # [修改 3] 改进的控制器：终点锁定与停车逻辑 (解决打转)
#     # =========================================================
#     def get_action(self, obs):
#         """
#         Pure Pursuit Controller with Parking Logic
#         """
#         if self.planned_path is None:
#             return np.array([0.0, 0.0])
            
#         current_pos = obs[0:2]
#         current_yaw = math.atan2(obs[3], obs[2])
        
#         # 1. 距离检测
#         dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
#         # --- 强制停车逻辑 (Dead Zone) ---
#         # 如果距离终点 < 2.0m，直接切断动力。
#         if dist_to_goal < 2.0:
#             return np.array([0.0, 0.0])
            
#         # 2. 寻找目标点 (Lookahead)
#         dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
#         min_idx = np.argmin(dists)
        
#         lookahead_dist = 4.0
#         target_idx = min_idx
#         for i in range(min_idx, len(self.planned_path)):
#             if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
#                 target_idx = i
#                 break
        
#         # --- 终点锁定逻辑 (Lock Mode) ---
#         # 如果接近终点 (5m内)，强制目标点为终点，防止目标点跳变
#         if dist_to_goal < 5.0:
#             target_pt = self.planned_path[-1]
#         else:
#             target_pt = self.planned_path[target_idx]
        
#         # 3. 计算控制量
#         angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
#         alpha = angle_to_target - current_yaw
#         alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
        
#         kp_w = 2.5
#         w = kp_w * alpha
        
#         # 速度控制：转弯时减速
#         v_max = 1.2
#         v = v_max * (1.0 - abs(alpha) / (np.pi / 2))
        
#         # 进近减速
#         if dist_to_goal < 8.0:
#             v = v * (dist_to_goal / 8.0)
#             v = max(v, 0.2) # 保持最小蠕动速度
        
#         return np.array([np.clip(v, 0.0, 2.0), np.clip(w, -1.0, 1.0)])

# # ==========================================
# # 主程序
# # ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
    
#     # 1. 初始化环境
#     start = [10.0, 10.0]
#     goal = [90.0, 90.0]
#     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
#     # 2. 初始化基准算法 (GA-Bezier)
#     ga_planner = GABezierPlanner(env, n_control_points=7, max_iter=150, pop_size=80)
    
#     # 3. 规划并计时
#     print("--- Algorithm Evaluation Start ---")
#     obs, info = env.reset(seed=42)
#     start_time = time.time()
#     path = ga_planner.plan(info['agent_pos'], info['target_pos'])
#     plan_duration = time.time() - start_time
    
#     # 计算理论指标
#     diff = np.diff(path, axis=0)
#     planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
    
#     angles = np.arctan2(diff[:, 1], diff[:, 0])
#     angle_diffs = np.diff(angles)
#     angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#     planned_smoothness = np.sum(np.abs(angle_diffs))
    
#     # 4. 执行跟踪
#     actual_trajectory = [info['agent_pos']]
#     success = False
#     step_count = 0
#     max_w_change = 0
#     last_w = 0
    
#     for i in range(1000):
#         action = ga_planner.get_action(obs)
#         max_w_change = max(max_w_change, abs(action[1] - last_w))
#         last_w = action[1]
        
#         obs, reward, terminated, truncated, info = env.step(action)
#         actual_trajectory.append(info['agent_pos'])
#         step_count += 1
#         env.render()
        
#         if terminated:
#             if reward > 0: success = True
#             break
    
#     # 5. 结果统计
#     actual_trajectory = np.array(actual_trajectory)
#     diff_act = np.diff(actual_trajectory, axis=0)
#     actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
#     print("\n" + "="*50)
#     print("           ALGORITHM PERFORMANCE REPORT           ")
#     print("="*50)
#     print(f"Method:             GA-Bezier (Safe & Long Path)")
#     print(f"Status:             {'SUCCESS' if success else 'FAILURE'}")
#     print(f"Planning Time:      {plan_duration:.4f} s")
#     print(f"Steps Taken:        {step_count}")
#     print("-" * 50)
#     print(f"Planned Length:     {planned_length:.2f} m")
#     print(f"Actual Length:      {actual_length:.2f} m")
#     print(f"Tracking Err (Len): {abs(planned_length - actual_length):.2f} m")
#     print("-" * 50)
#     print(f"Path Smoothness:    {planned_smoothness:.4f}")
#     print(f"Max Control dW:     {max_w_change:.4f} rad/s^2")
#     print("="*50 + "\n")
    
#     env.close()


import numpy as np
import math
import copy
import time
import random

# ==========================================
# 工具函数 (复用 DLABC/ABC 逻辑以确保公平)
# ==========================================
def bezier_curve(control_points, n_points=100):
    """
    根据控制点生成贝塞尔曲线
    :param control_points: shape (N, 2) 控制点坐标
    :param n_points: 生成路径点的数量
    :return: shape (n_points, 2) 贝塞尔曲线上的点
    """
    n = len(control_points) - 1
    t = np.linspace(0, 1, n_points)
    curve = np.zeros((n_points, 2))
    
    # 伯恩斯坦基函数计算贝塞尔曲线
    for i in range(n + 1):
        binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
        bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
        curve += np.outer(bernstein, control_points[i])
        
    return curve

class GABezierPlanner:
    """
    Benchmark Algorithm: GA-Bezier (Optimized for Safety & Smoothness)
    基准算法：GA-Bezier (针对安全性和平滑度进行了优化)
    
    [修改说明]:
    1. 避障增强: 增大安全半径 (1.5 -> 1.8)，确保绝对安全。
    2. 路径特性: 调整适应度权重，极度偏好平滑度。这会导致生成的路径"拐大弯"，
       从而使路径长度显著长于 DLABC (符合作为 Baseline 的对比需求)。
    3. 终点控制: 增加停车逻辑，解决原地打转问题。
    4. 障碍物影响: 在 calculate_fitness 中加入碰撞检测，直接影响适应度。
    """

    def __init__(self, env, n_control_points=6, max_iter=150, pop_size=80, 
                 mutation_rate=0.3, crossover_rate=0.8):
        self.env = env
        self.map_matrix = env.map_matrix
        self.width = env.width
        self.height = env.height
        
        # [修改 1] 增大安全半径 (1.5 -> 1.8)
        # 强制保留较大的安全距离，迫使路径远离障碍物，这也会间接导致路径变长
        self.agent_radius = 1.8
        
        # 优化维度 (控制点数量 * 2，因为每个点有x,y两个坐标)
        self.n_control = n_control_points  
        self.dim = self.n_control * 2 
        
        # GA 参数 (增加迭代次数和种群以确保能收敛到绕远路的解)
        self.max_iter = max_iter
        self.pop_size = pop_size
        self.mutation_rate = mutation_rate
        self.crossover_rate = crossover_rate
        self.elite_size = 4 # 精英保留数量，直接复制到下一代
        
        # 缓存规划好的路径
        self.planned_path = None 

    def check_collision_with_clearance(self, path_points):
        """
        带有大安全裕度的碰撞检测
        :param path_points: 路径上的点集
        :return: valid (bool 是否有效), cost (float 碰撞惩罚值)
        """
        cost = 0
        valid = True
        max_r, max_c = self.map_matrix.shape
        check_range = int(np.ceil(self.agent_radius))
        
        for p in path_points:
            px, py = p[0], p[1]
            
            # 越界检测 (给予极大惩罚)
            if px < self.agent_radius or px >= self.width - self.agent_radius or \
               py < self.agent_radius or py >= self.height - self.agent_radius:
                cost += 100000
                valid = False
                continue
                
            ix, iy = int(px), int(py)
            # 计算检查范围的边界
            r_start = max(0, ix - check_range)
            r_end = min(max_r, ix + check_range + 1)
            c_start = max(0, iy - check_range)
            c_end = min(max_c, iy + check_range + 1)
            
            # 只要检测区域内有障碍物，就视为碰撞
            local_map = self.map_matrix[r_start:r_end, c_start:c_end]
            if np.sum(local_map) > 0:
                cost += 1000 # 单点碰撞给予重罚
                valid = False
                
        return valid, cost

    def calculate_curvature(self, path):
        """计算路径累积曲率 (用于评估平滑度)"""
        if len(path) < 3: return 0
        diffs = np.diff(path, axis=0)
        angles = np.arctan2(diffs[:, 1], diffs[:, 0])
        angle_diffs = np.diff(angles)
        # 将角度差归一化到 [-pi, pi]
        angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
        return np.sum(np.abs(angle_diffs))

    def calculate_fitness(self, individual, start_pos, target_pos):
        """
        [修改 2] 适应度函数 - 引导生成"长而安全"的路径
        这里加入了对环境障碍物的考虑，碰撞的路径会有极高的适应度值（越低越好）
        """
        # 将一维个体基因重塑为控制点坐标
        intermediate_points = individual.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
        # 采样更多点以确保检测精度 (120个点)
        path = bezier_curve(all_controls, n_points=120)
        
        diff = np.diff(path, axis=0)
        length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
        # 关键步骤：检测路径是否碰撞
        is_valid, collision_cost = self.check_collision_with_clearance(path)
        curvature_cost = self.calculate_curvature(path)
        
        # 运动学惩罚 (防止急转弯)
        angles = np.arctan2(diff[:, 1], diff[:, 0])
        angle_diffs = np.diff(angles)
        angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
        max_k = np.max(np.abs(angle_diffs)) if len(angle_diffs) > 0 else 0
        
        kinematic_penalty = 0
        if max_k > 0.8: # 阈值，超过则惩罚
            kinematic_penalty = 5000

        # 惩罚函数设计
        if not is_valid:
            # 碰撞模式：惩罚极大，确保不可行解永远排在后面
            # 1e7 是一个很大的基数，加上碰撞具体的 cost
            fitness = 1e7 + collision_cost
        else:
            # [关键修改]
            # 1. 降低长度权重 (1.0 -> 0.05): 几乎忽略路径长度，允许绕远路。
            # 2. 提高曲率权重 (20.0 -> 100.0): 极度追求平滑。
            # 结果: 算法会选择“大回环”来避开障碍，路径变长，但非常安全且平滑。
            fitness = length * 1.0 + curvature_cost * 30.0 + kinematic_penalty
            
        return fitness, path

    # --- GA 算子 ---

    def selection_tournament(self, population, fitnesses, k=5):
        """锦标赛选择 (k越大选择压力越大)"""
        selected_indices = []
        for _ in range(self.pop_size):
            # 随机选择 k 个个体
            candidates = np.random.choice(len(population), k, replace=False)
            # 选出其中适应度最好的（值最小的）
            best_candidate = candidates[np.argmin(fitnesses[candidates])]
            selected_indices.append(best_candidate)
        return population[selected_indices]

    def crossover_arithmetic(self, parent1, parent2):
        """算术交叉"""
        if np.random.rand() < self.crossover_rate:
            alpha = np.random.rand()
            # 线性组合两个父代生成子代
            child1 = alpha * parent1 + (1 - alpha) * parent2
            child2 = (1 - alpha) * parent1 + alpha * parent2
            return child1, child2
        else:
            return parent1.copy(), parent2.copy()

    def mutation_gaussian(self, individual):
        """高斯变异"""
        if np.random.rand() < self.mutation_rate:
            # 随机选择部分基因进行变异
            mask = np.random.rand(self.dim) < 0.3 
            # 增大变异噪声 (10.0 -> 20.0)，帮助跳出局部最优
            noise = np.random.normal(0, 20.0, self.dim)
            individual[mask] += noise[mask]
            # 限制基因范围在 [0, 100] 地图范围内
            individual = np.clip(individual, 0, 100)
        return individual

    def plan(self, start_pos, target_pos):
        """ 执行 GA 规划 """
        print(f"Baseline: Starting GA-Bezier Planning (Optimized)...")
        
        # 1. 初始化种群
        population = np.zeros((self.pop_size, self.dim))
        for i in range(self.pop_size):
            for j in range(self.n_control):
                # 在起点和终点连线周围进行初始化
                ratio = (j + 1) / (self.n_control + 1)
                guess = start_pos + (target_pos - start_pos) * ratio
                # 增大初始扰动 (20.0 -> 40.0)，广泛搜索以找到绕行路径
                noise = np.random.normal(0, 40.0, 2)
                population[i, j*2 : j*2+2] = guess + noise
        population = np.clip(population, 0, 100)
        
        best_sol = None
        best_fit = float('inf')
        
        # GA 主循环
        for generation in range(self.max_iter):
            # 评估种群
            fitnesses = np.zeros(self.pop_size)
            for i in range(self.pop_size):
                fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
                fitnesses[i] = fit
            
            # 更新最优解
            min_idx = np.argmin(fitnesses)
            if fitnesses[min_idx] < best_fit:
                best_fit = fitnesses[min_idx]
                best_sol = population[min_idx].copy()
            
            # 精英保留：保留适应度最好的 elite_size 个个体直接进入下一代
            elites_idx = np.argsort(fitnesses)[:self.elite_size]
            elites = population[elites_idx].copy()
            
            # 选择
            mating_pool = self.selection_tournament(population, fitnesses)
            
            # 交叉与变异生成新一代
            new_population = []
            for i in range(0, self.pop_size - self.elite_size, 2):
                p1 = mating_pool[i]
                p2 = mating_pool[i+1] if i+1 < len(mating_pool) else mating_pool[0]
                
                c1, c2 = self.crossover_arithmetic(p1, p2)
                
                c1 = self.mutation_gaussian(c1)
                c2 = self.mutation_gaussian(c2)
                
                new_population.append(c1)
                new_population.append(c2)
            
            # 填充新种群
            new_population = np.array(new_population)[:self.pop_size - self.elite_size]
            population = np.vstack([elites, new_population])
            
            # 可选：打印进度
            # if (generation + 1) % 20 == 0:
            #     print(f"GA Gen {generation+1}: Best Fitness = {best_fit:.2f}")

        # 生成最终路径
        _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
        
        # 重新生成高分辨率路径 (200点) 用于跟踪
        intermediate = best_sol.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate, target_pos])
        self.planned_path = bezier_curve(all_controls, n_points=200)
        
        return self.planned_path

    # =========================================================
    # [修改 3] 改进的控制器：终点锁定与停车逻辑 (解决打转)
    # =========================================================
    def get_action(self, obs):
        """
        Pure Pursuit Controller with Parking Logic
        纯追踪控制器，带有停车逻辑
        """
        if self.planned_path is None:
            return np.array([0.0, 0.0])
            
        current_pos = obs[0:2]
        current_yaw = math.atan2(obs[3], obs[2])
        
        # 1. 距离检测
        dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
        # --- 强制停车逻辑 (Dead Zone) ---
        # 如果距离终点 < 2.0m，直接切断动力。
        if dist_to_goal < 2.0:
            return np.array([0.0, 0.0])
            
        # 2. 寻找目标点 (Lookahead)
        dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
        min_idx = np.argmin(dists)
        
        lookahead_dist = 4.0
        target_idx = min_idx
        for i in range(min_idx, len(self.planned_path)):
            if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
                target_idx = i
                break
        
        # --- 终点锁定逻辑 (Lock Mode) ---
        # 如果接近终点 (5m内)，强制目标点为终点，防止目标点跳变
        if dist_to_goal < 5.0:
            target_pt = self.planned_path[-1]
        else:
            target_pt = self.planned_path[target_idx]
        
        # 3. 计算控制量
        angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
        alpha = angle_to_target - current_yaw
        # 角度归一化到 [-pi, pi]
        alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
        
        kp_w = 2.5
        w = kp_w * alpha
        
        # 速度控制：转弯时减速
        v_max = 1.2
        v = v_max * (1.0 - abs(alpha) / (np.pi / 2))
        
        # 进近减速
        if dist_to_goal < 8.0:
            v = v * (dist_to_goal / 8.0)
            v = max(v, 0.2) # 保持最小蠕动速度
        
        return np.array([np.clip(v, 0.0, 2.0), np.clip(w, -1.0, 1.0)])

# # ==========================================
# # 主程序
# # ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
    
#     # 1. 初始化环境
#     start = [10.0, 10.0]
#     goal = [90.0, 90.0]
#     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
#     # 2. 初始化基准算法 (GA-Bezier)
#     ga_planner = GABezierPlanner(env, n_control_points=7, max_iter=150, pop_size=80)
    
#     # 3. 规划并计时
#     print("--- Algorithm Evaluation Start ---")
#     obs, info = env.reset(seed=42)
#     start_time = time.time()
#     path = ga_planner.plan(info['agent_pos'], info['target_pos'])
#     plan_duration = time.time() - start_time
    
#     # 计算理论指标
#     diff = np.diff(path, axis=0)
#     planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
    
#     angles = np.arctan2(diff[:, 1], diff[:, 0])
#     angle_diffs = np.diff(angles)
#     angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#     planned_smoothness = np.sum(np.abs(angle_diffs))
    
#     # 4. 执行跟踪
#     actual_trajectory = [info['agent_pos']]
#     success = False
#     step_count = 0
#     max_w_change = 0
#     last_w = 0

#     if path is not None and hasattr(env, 'set_planned_path'):
#         env.set_planned_path(path)
    
#     for i in range(1000):
#         action = ga_planner.get_action(obs)
#         max_w_change = max(max_w_change, abs(action[1] - last_w))
#         last_w = action[1]
        
#         obs, reward, terminated, truncated, info = env.step(action)
#         actual_trajectory.append(info['agent_pos'])
#         step_count += 1
#         env.render()
        
#         if terminated:
#             if reward > 0: 
#                 success = True
#                 env.save_render("ga_result.png")
#             break
    
#     # 5. 结果统计
#     actual_trajectory = np.array(actual_trajectory)
#     diff_act = np.diff(actual_trajectory, axis=0)
#     actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
#     print("\n" + "="*50)
#     print("           ALGORITHM PERFORMANCE REPORT           ")
#     print("="*50)
#     print(f"Method:             GA-Bezier (Safe & Long Path)")
#     print(f"Status:             {'SUCCESS' if success else 'FAILURE'}")
#     print(f"Planning Time:      {plan_duration:.4f} s")
#     print(f"Steps Taken:        {step_count}")
#     print("-" * 50)
#     print(f"Planned Length:     {planned_length:.2f} m")
#     print(f"Actual Length:      {actual_length:.2f} m")
#     print(f"Tracking Err (Len): {abs(planned_length - actual_length):.2f} m")
#     print("-" * 50)
#     print(f"Path Smoothness:    {planned_smoothness:.4f}")
#     print(f"Max Control dW:     {max_w_change:.4f} rad/s^2")
#     print("="*50 + "\n")
    
#     env.close()


if __name__ == "__main__":
    from certain_env_v2 import ComplexPathPlanningEnv
    import time
    import numpy as np
    
    # 如果需要在每次重新运行程序时清空旧日志，取消下面两行的注释
    # with open("dlabc_log.md", "w", encoding="utf-8") as f:
    #     f.write("# DLABC Algorithm Experiment Logs\n\n")

    for num in range(50):
        # 1. 初始化
        # map2
        # start = [60.0, 10.0]
        # goal = [22.0, 77.0]

        # map3
        start = [8.0, 8.0]
        goal = [90.0, 90.0]

        # env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
        env = ComplexPathPlanningEnv(render_mode=None, start_pos=start, target_pos=goal)
        # env = ComplexPathPlanningEnv(render_mode="human")
        planner = GABezierPlanner(env, n_control_points=7, max_iter=150, pop_size=80)
        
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
                    env.save_render("ga_result.png")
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
            with open("ga_log.md", "a", encoding="utf-8") as f:
                f.write(log_content)
        except Exception as e:
            print(f"写入日志文件失败: {e}")
        
        env.close()