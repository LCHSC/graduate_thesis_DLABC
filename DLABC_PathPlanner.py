import numpy as np
import math
import copy
import time

# 引入贝塞尔曲线计算所需的库 (无需额外安装，基于numpy)
def bezier_curve(control_points, n_points=100):
    """
    根据控制点生成贝塞尔曲线
    :param control_points: shape (N, 2)
    :param n_points: 生成路径点的数量
    :return: shape (n_points, 2)
    """
    n = len(control_points) - 1
    t = np.linspace(0, 1, n_points)
    curve = np.zeros((n_points, 2))
    
    # 预计算阶乘可优化性能
    for i in range(n + 1):
        # 伯恩斯坦基函数
        binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
        bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
        curve += np.outer(bernstein, control_points[i])
        
    return curve

class DLABC_PathPlanner:
    """
    基于 DLABC (Dynamic-weight Lévy Artificial Bee Colony) 的连续路径规划器
    
    [论文改进版 v2.2]
    改进点:
    1. 引入原地转向(Pivot Turn)机制解决终点震荡。
    2. 增强适应度函数中的运动学约束(曲率惩罚)。
    3. 优化路径平滑度。
    """
    
    def __init__(self, env, n_control_points=6, max_iter=60, colony_size=30):
        # 适当减少种群和迭代次数以提升规划速度，依靠更好的初始化和搜索策略保证质量
        self.env = env
        self.map_matrix = env.map_matrix
        self.width = env.width
        self.height = env.height
        
        # 智能体参数
        self.agent_radius = 1.5  # 智能体半宽(1.0) + 安全缓冲(0.5)
        
        # 优化参数
        self.n_control = n_control_points  
        self.dim = self.n_control * 2      
        self.max_iter = max_iter
        self.colony_size = colony_size
        self.limit = 5                     
        
        # DLABC 超参数
        self.w_max = 0.9
        self.w_min = 0.4
        self.levy_beta = 1.5
        
        # 缓存
        self.planned_path = None 

    def adaptive_weight(self, t):
        """ [源自论文 Eq.8] 动态权重更新 """
        decay = (self.w_max - self.w_min) * (t / self.max_iter)**0.5
        oscillation = 0.1 * np.sin(np.pi * t / (self.max_iter / 5)) 
        return self.w_max - decay + oscillation

    def levy_flight(self):
        """ [源自论文 Eq.9] 生成 Lévy 飞行步长 """
        sigma_u = (math.gamma(1 + self.levy_beta) * np.sin(np.pi * self.levy_beta / 2) / 
                   (math.gamma((1 + self.levy_beta) / 2) * self.levy_beta * 2 ** ((self.levy_beta - 1) / 2))) ** (1 / self.levy_beta)
        u = np.random.normal(0, sigma_u, self.dim)
        v = np.random.normal(0, 1, self.dim)
        step = u / (np.abs(v) ** (1 / self.levy_beta))
        return step

    def check_collision_with_clearance(self, path_points):
        """
        带有安全裕度的碰撞检测
        """
        cost = 0
        valid = True
        max_r, max_c = self.map_matrix.shape
        check_range = int(np.ceil(self.agent_radius))
        
        for p in path_points:
            px, py = p[0], p[1]
            
            # 1. 越界检测
            if px < self.agent_radius or px >= self.width - self.agent_radius or \
               py < self.agent_radius or py >= self.height - self.agent_radius:
                cost += 10000
                valid = False
                continue
                
            # 2. 障碍物膨胀检测
            ix, iy = int(px), int(py)
            r_start = max(0, ix - check_range)
            r_end = min(max_r, ix + check_range + 1)
            c_start = max(0, iy - check_range)
            c_end = min(max_c, iy + check_range + 1)
            
            # 提取局部地图区域
            local_map = self.map_matrix[r_start:r_end, c_start:c_end]
            if np.sum(local_map) > 0:
                cost += 100 # 大幅增加碰撞惩罚
                valid = False
                
        return valid, cost

    def calculate_metrics(self, path):
        """计算路径的长度和曲率总和"""
        if len(path) < 3: return 0, 0
        
        diffs = np.diff(path, axis=0)
        # 长度
        length = np.sum(np.sqrt(np.sum(diffs**2, axis=1)))
        
        # 曲率 (转角绝对值之和)
        angles = np.arctan2(diffs[:, 1], diffs[:, 0])
        angle_diffs = np.diff(angles)
        # 归一化到 [-pi, pi]
        angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
        curvature = np.sum(np.abs(angle_diffs))
        
        # 最大瞬时曲率 (用于运动学约束)
        max_k = np.max(np.abs(angle_diffs))
        
        return length, curvature, max_k

    def calculate_fitness(self, solution, start_pos, target_pos):
        """
        适应度函数: 综合考虑长度、安全性、平滑度和运动学约束
        """
        intermediate_points = solution.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
        # 采样点数: 100 (保证检测精度)
        path = bezier_curve(all_controls, n_points=100)
        
        is_valid, collision_cost = self.check_collision_with_clearance(path)
        length, curvature, max_k = self.calculate_metrics(path)
        
        # 惩罚项配置
        # 如果最大转角超过一定阈值(如0.5弧度/步)，说明路径太急，难以跟踪
        kinematic_penalty = 0
        if max_k > 0.5: 
            kinematic_penalty = 5000 

        if not is_valid:
            # 碰撞模式: 优先解决碰撞
            fitness = 100000 + collision_cost + length * 0.1
        else:
            # 可行模式: 优化长度和平滑度
            # 提高曲率权重 (30.0) 以确保路径非常平滑
            fitness = length + curvature * 30.0 + kinematic_penalty
            
        return fitness, path

    def plan(self, start_pos, target_pos):
        """ 执行 DLABC 算法 """
        print(f"Starting DLABC Planning from {start_pos} to {target_pos}...")
        
        # 智能初始化: 在起终点连线上生成带噪声的控制点
        population = np.zeros((self.colony_size, self.dim))
        for i in range(self.colony_size):
            for j in range(self.n_control):
                ratio = (j + 1) / (self.n_control + 1)
                guess = start_pos + (target_pos - start_pos) * ratio
                noise = np.random.normal(0, 15.0, 2) # 噪声范围
                population[i, j*2 : j*2+2] = guess + noise
        population = np.clip(population, 0, 100)

        fitnesses = np.zeros(self.colony_size)
        trials = np.zeros(self.colony_size)
        best_sol = None
        best_fit = float('inf')
        
        # 初始评估
        for i in range(self.colony_size):
            fit, _ = self.calculate_fitness(population[i], start_pos, target_pos)
            fitnesses[i] = fit
            if fit < best_fit:
                best_fit = fit
                best_sol = population[i].copy()

        # 主循环
        for t in range(self.max_iter):
            w = self.adaptive_weight(t)
            
            # 1. 雇佣蜂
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
                    
            # 2. 跟随蜂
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
            
            # 3. 侦查蜂
            for i in range(self.colony_size):
                if trials[i] > self.limit:
                    elite = best_sol 
                    levy_step = self.levy_flight()
                    new_sol = elite + 2.0 * levy_step 
                    new_sol = np.clip(new_sol, 0, 100)
                    new_fit, _ = self.calculate_fitness(new_sol, start_pos, target_pos)
                    population[i] = new_sol
                    fitnesses[i] = new_fit
                    trials[i] = 0
            
            # 更新全局最优
            min_idx = np.argmin(fitnesses)
            if fitnesses[min_idx] < best_fit:
                best_fit = fitnesses[min_idx]
                best_sol = population[min_idx].copy()
                
        # 生成最终高分辨率路径 (200点) 用于跟踪
        _, final_path = self.calculate_fitness(best_sol, start_pos, target_pos)
        intermediate = best_sol.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate, target_pos])
        self.planned_path = bezier_curve(all_controls, n_points=200)
        
        print("Planning Finished.")
        return self.planned_path

    def get_action(self, obs):
        """
        [改进版] 路径跟踪控制器
        修复了靠近终点时原地打转的问题
        """
        if self.planned_path is None:
            return np.array([0.0, 0.0])
            
        current_pos = obs[0:2]
        current_yaw = math.atan2(obs[3], obs[2])
        
        # 1. 计算与终点的距离
        dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
        # [修改点 1] 硬性停止死区
        # 如果距离终点小于 2.0 米，直接刹车，防止在终点反复调整
        if dist_to_goal < 2.0:
            return np.array([0.0, 0.0])

        # 2. 目标点选择 (Lookahead)
        dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
        min_idx = np.argmin(dists)
        
        # [修改点 2] 终点目标锁定
        # 如果距离终点小于 5.0 米，强制锁定最后一个点为目标
        # 防止目标点在终点附近因为搜索逻辑而跳变
        if dist_to_goal < 5.0:
            target_pt = self.planned_path[-1]
        else:
            # 正常巡航时的前瞻逻辑
            base_lookahead = 3.5
            lookahead_dist = base_lookahead
            target_idx = min_idx
            for i in range(min_idx, len(self.planned_path)):
                if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
                    target_idx = i
                    break
            target_pt = self.planned_path[target_idx]
        
        # 3. 计算角度误差
        angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
        alpha = angle_to_target - current_yaw
        alpha = (alpha + np.pi) % (2 * np.pi) - np.pi # 归一化 [-pi, pi]
        
        # 4. 控制逻辑
        pivot_threshold = np.radians(45) # 45度阈值
        
        # [修改点 3] 智能原地转向逻辑
        # 只有在距离终点较远 (>3.0m) 时才允许原地转向 (v=0)
        # 靠近终点时，即使角度不正，也强制给一点向前速度，避免原地卡死
        if abs(alpha) > pivot_threshold and dist_to_goal > 3.0:
            v = 0.0 
            w = np.clip(2.0 * alpha, -1.0, 1.0) # 快速旋转对齐
        else:
            # 正常行驶模式
            kp_w = 2.5
            w = kp_w * alpha
            
            # 速度根据角度动态调整 (转弯减速)
            v_max = 1.5
            v = v_max * (1.0 - abs(alpha) / pivot_threshold)
            
            # [修改点 4] 进近时的最小速度保证
            if dist_to_goal < 8.0:
                v *= (dist_to_goal / 8.0)
                # 关键：保留一个最小蠕动速度 (0.2)，防止速度降为0导致无法抵达最后几厘米
                v = max(v, 0.2) 
            
            v = np.clip(v, 0.0, 2.0)
            w = np.clip(w, -1.0, 1.0)
            
        return np.array([v, w])

# ... (保留上面的 DLABC_PathPlanner 类定义和 imports 不变) ...

# ==========================================
# 新增: 随机合法点生成函数
# ==========================================
def get_random_valid_positions(env, safe_margin=3.0, min_dist=40.0):
    """
    在地图中随机生成合法的起点和终点
    :param env: 环境对象 (用于读取地图)
    :param safe_margin: 距离障碍物和边界的安全边距
    :param min_dist: 起点和终点之间的最小距离
    :return: start_pos, target_pos
    """
    width = env.width
    height = env.height
    map_matrix = env.map_matrix
    
    def get_random_point():
        while True:
            # 在地图范围内随机采样
            x = np.random.uniform(safe_margin, width - safe_margin)
            y = np.random.uniform(safe_margin, height - safe_margin)
            
            # 检查该点是否在障碍物内 (考虑一定半径的矩形区域)
            ix, iy = int(x), int(y)
            # 简单检查中心点
            if map_matrix[ix, iy] == 0:
                # 稍微严格一点，检查周围 2x2 区域确保不是紧贴墙壁
                if np.sum(map_matrix[ix-1:ix+2, iy-1:iy+2]) == 0:
                    return np.array([x, y])

    while True:
        # 1. 随机生成起点
        start_pos = get_random_point()
        
        # 2. 随机生成终点
        target_pos = get_random_point()
        
        # 3. 检查起点和终点的距离
        dist = np.linalg.norm(start_pos - target_pos)
        
        # 如果距离足够远，则接受
        if dist > min_dist:
            return start_pos, target_pos



# 渲染
# ==========================================
# 集成测试与性能统计
# ==========================================
if __name__ == "__main__":
    from certain_env_v2 import ComplexPathPlanningEnv

    # 1. 初始化
    # 图1
    # start = [10.0, 10.0]
    # goal = [90.0, 90.0]
    # start = [50.0, 20.0]
    # goal = [25.0, 75.0]

    # 图2 multi_chamber
    # start = [60.0, 10.0]
    # goal = [22.0, 77.0]

    # map3
    start = [8.0, 8.0]
    goal = [90.0, 90.0]

    env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    # env = ComplexPathPlanningEnv(render_mode=None, start_pos=start, target_pos=goal)
    # env = ComplexPathPlanningEnv(render_mode="human")
    planner = DLABC_PathPlanner(env, n_control_points=7, max_iter=80, colony_size=40)
    
    # 2. 规划并计时
    print("--- Algorithm Evaluation Start ---")
    start_time = time.time()
    obs, info = env.reset(seed=42)
    path = planner.plan(info['agent_pos'], info['target_pos'])
    plan_duration = time.time() - start_time
    
    # 计算规划路径的理论指标
    diff = np.diff(path, axis=0)
    planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
    
    # 计算规划路径的平滑度 (曲率积分)
    angles = np.arctan2(diff[:, 1], diff[:, 0])
    angle_diffs = np.diff(angles)
    angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
    planned_smoothness = np.sum(np.abs(angle_diffs))
    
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
                env.save_render("result.png")
            else: collision = True
            break
            
    # 4. 性能指标统计
    actual_trajectory = np.array(actual_trajectory)
    diff_act = np.diff(actual_trajectory, axis=0)
    actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
    print("\n" + "="*50)
    print("           ALGORITHM PERFORMANCE REPORT           ")
    print("="*50)
    print(f"Status:             {'SUCCESS [Reached Goal]' if success else 'FAILURE [Collision/Timeout]'}")
    print(f"Planning Time:      {plan_duration:.4f} s")
    print(f"Steps Taken:        {step_count}")
    print("-" * 50)
    print(f"Planned Length:     {planned_length:.2f} m")
    print(f"Actual Length:      {actual_length:.2f} m")
    print(f"Tracking Err (Len): {abs(planned_length - actual_length):.2f} m")
    print("-" * 50)
    print(f"Path Smoothness:    {planned_smoothness:.4f} (Lower is smoother)")
    print(f"Max Control dW:     {max_w_change:.4f} rad/s^2")
    print("="*50 + "\n")
    
    env.close()


# 重复实验
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
#     import time
#     import numpy as np
    
#     # 如果需要在每次重新运行程序时清空旧日志，取消下面两行的注释
#     # with open("dlabc_log.md", "w", encoding="utf-8") as f:
#     #     f.write("# DLABC Algorithm Experiment Logs\n\n")

#     for num in range(50):
#         # 1. 初始化
#         start = [10.0, 10.0]
#         goal = [90.0, 90.0]
#         # env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
#         env = ComplexPathPlanningEnv(render_mode=None, start_pos=start, target_pos=goal)
#         # env = ComplexPathPlanningEnv(render_mode="human")
#         planner = DLABC_PathPlanner(env, n_control_points=7, max_iter=80, colony_size=40)
        
#         # 2. 规划并计时
#         print(f"--- Experiment {num+1} Algorithm Evaluation Start ---")
#         start_time = time.time()
#         obs, info = env.reset(seed=42)
#         path = planner.plan(info['agent_pos'], info['target_pos'])
#         plan_duration = time.time() - start_time
        
#         # 计算规划路径的理论指标
#         # 增加容错，防止规划失败path为None导致报错
#         if path is not None:
#             diff = np.diff(path, axis=0)
#             planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
            
#             # 计算规划路径的平滑度 (曲率积分)
#             angles = np.arctan2(diff[:, 1], diff[:, 0])
#             angle_diffs = np.diff(angles)
#             angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#             planned_smoothness = np.sum(np.abs(angle_diffs))
#         else:
#             planned_length = 0.0
#             planned_smoothness = 0.0
        
#         # 3. 跟踪执行
#         actual_trajectory = [info['agent_pos']]
#         success = False
#         collision = False
#         step_count = 0
        
#         # 记录执行过程中的最大转角变化 (用于评估平滑控制)
#         max_w_change = 0
#         last_w = 0
        
#         if path is not None and hasattr(env, 'set_planned_path'):
#             env.set_planned_path(path)

#         for i in range(1000): # Max steps
#             action = planner.get_action(obs)
            
#             # 记录 w 变化
#             max_w_change = max(max_w_change, abs(action[1] - last_w))
#             last_w = action[1]
            
#             obs, reward, terminated, truncated, info = env.step(action)
#             actual_trajectory.append(info['agent_pos'])
#             step_count += 1
            
#             # env.render()
            
#             if terminated:
#                 if reward > 0: 
#                     success = True
#                     # env.save_render("result.png")
#                 else: collision = True
#                 break
                
#         # 4. 性能指标统计
#         actual_trajectory = np.array(actual_trajectory)
#         if len(actual_trajectory) > 1:
#             diff_act = np.diff(actual_trajectory, axis=0)
#             actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
#         else:
#             actual_length = 0.0
        
#         # 构建日志内容字符串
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
        
#         # 打印到控制台
#         print(log_content)
        
#         # 写入到文件
#         try:
#             with open("dlabc_log.md", "a", encoding="utf-8") as f:
#                 f.write(log_content)
#         except Exception as e:
#             print(f"写入日志文件失败: {e}")
        
#         env.close()