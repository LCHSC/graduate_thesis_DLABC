import numpy as np
import math
import time
import copy

# ==========================================
# 工具函数: 贝塞尔曲线生成
# ==========================================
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
    
    # 伯恩斯坦基函数计算
    for i in range(n + 1):
        binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
        bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
        curve += np.outer(bernstein, control_points[i])
        
    return curve

class MGJO_PathPlanner:
    """
    [修正版] 强避障 MGJO 路径规划器
    参考 ABC_Obstacle_Aware_Planner 的避障策略：
    1. 引入高密度路径检测。
    2. 引入'死亡惩罚' (Death Penalty) 机制。
    """

    def __init__(self, env, n_control_points=6, max_iter=150, pop_size=60):
        self.env = env
        self.map_matrix = env.map_matrix
        self.width = env.width
        self.height = env.height
        
        # [参考策略] 较大的安全半径，强迫路径远离墙壁
        self.safe_radius = 2.5
        
        # 优化参数
        self.n_control = n_control_points  
        self.dim = self.n_control * 2      
        self.max_iter = max_iter
        self.pop_size = pop_size
        
        # 搜索边界
        self.lb = 0
        self.ub = 100
        
        self.planned_path = None 

    def check_path_collision(self, path):
        """
        [完全参照 ABC 代码] 检测整条路径是否碰撞
        :return: (bool 是否碰撞, float 碰撞程度代价)
        """
        max_r, max_c = self.map_matrix.shape
        check_range = int(np.ceil(self.safe_radius))
        
        collision_cost = 0.0
        is_hit = False
        
        # 遍历密集路径点
        for p in path:
            px, py = p[0], p[1]
            
            # 1. 越界检测
            if px < self.safe_radius or px >= self.width - self.safe_radius or \
               py < self.safe_radius or py >= self.height - self.safe_radius:
                return True, 10000.0
            
            # 2. 障碍物区域检测
            ix, iy = int(px), int(py)
            
            # 先检查中心
            if self.map_matrix[ix, iy] == 1:
                return True, 10000.0
            
            # 再检查膨胀区域
            r_start = max(0, ix - check_range)
            r_end = min(max_r, ix + check_range + 1)
            c_start = max(0, iy - check_range)
            c_end = min(max_c, iy + check_range + 1)
            
            local_area = self.map_matrix[r_start:r_end, c_start:c_end]
            if np.sum(local_area) > 0:
                is_hit = True
                collision_cost += 100.0 
                
        return is_hit, collision_cost

    def calculate_fitness(self, solution, start_pos, target_pos):
        """
        [完全参照 ABC 代码] 适应度函数
        """
        # 1. 解码
        intermediate_points = solution.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
        # 2. 生成高密度路径 (100点)
        path = bezier_curve(all_controls, n_points=100)
        
        # 3. 计算指标
        diff = np.diff(path, axis=0)
        length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
        angles = np.arctan2(diff[:, 1], diff[:, 0])
        angle_diffs = np.diff(angles)
        angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
        curvature = np.sum(np.abs(angle_diffs))
        
        # 4. 碰撞检测
        is_collision, collision_cost = self.check_path_collision(path)
        
        # 5. 评分逻辑 (死亡惩罚)
        if is_collision:
            # 碰撞解：给天文数字惩罚，迫使 MGJO 放弃此解
            fitness = 1e9 + collision_cost 
        else:
            # 可行解：权重配置参照 ABC (长度 1.0, 平滑 20.0)
            fitness = length * 1.0 + curvature * 20.0
            
        return fitness

    def levy_flight(self, beta=1.5):
        """ Levy 飞行步长 """
        sigma_u = (math.gamma(1 + beta) * np.sin(np.pi * beta / 2) / 
                   (math.gamma((1 + beta) / 2) * beta * 2 ** ((beta - 1) / 2))) ** (1 / beta)
        u = np.random.normal(0, sigma_u, self.dim)
        v = np.random.normal(0, 1, self.dim)
        step = u / (np.abs(v) ** (1 / beta))
        return step

    def initialization(self, start_pos, target_pos):
        """ 
        初始化策略：参照 ABC，在连线附近施加高斯噪声 
        """
        population = np.zeros((self.pop_size, self.dim))
        for i in range(self.pop_size):
            for j in range(self.n_control):
                ratio = (j + 1) / (self.n_control + 1)
                guess = start_pos + (target_pos - start_pos) * ratio
                # 噪声设为 30.0，与 ABC 代码保持一致，确保覆盖全图
                noise = np.random.normal(0, 30.0, 2) 
                population[i, j*2 : j*2+2] = guess + noise
        return np.clip(population, self.lb, self.ub)

    def plan(self, start_pos, target_pos):
        """ 执行 MGJO 规划 """
        print(f"MGJO-Obstacle-Aware: Planning Started...")
        
        # 1. 初始化
        population = self.initialization(start_pos, target_pos)
        
        male_pos = np.zeros(self.dim)
        male_score = float('inf')
        female_pos = np.zeros(self.dim)
        female_score = float('inf')
        
        # 初始评估
        for i in range(self.pop_size):
            fit = self.calculate_fitness(population[i], start_pos, target_pos)
            if fit < male_score:
                male_score = fit
                male_pos = population[i].copy()
            elif fit < female_score:
                female_score = fit
                female_pos = population[i].copy()
        
        # 2. 迭代主循环
        for t in range(self.max_iter):
            # 非线性能量衰减
            E1 = 1.5 * (1 - (t / self.max_iter)**2)
            rl = 0.05 * self.levy_flight(beta=1.5)
            
            for i in range(self.pop_size):
                r0 = np.random.rand()
                E = E1 * (2 * r0 - 1)
                
                # 位置更新
                if abs(E) >= 1: # 探索 (Exploration)
                    population[i] = male_pos - E * np.abs(male_pos - rl * population[i])
                else: # 开发 (Exploitation)
                    pos_m = male_pos - E * np.abs(male_pos - rl * population[i])
                    pos_fm = female_pos - E * np.abs(female_pos - rl * population[i])
                    population[i] = (pos_m + pos_fm) / 2
                
                # 边界约束
                population[i] = np.clip(population[i], self.lb, self.ub)
                
            # 更新最优解
            for i in range(self.pop_size):
                fit = self.calculate_fitness(population[i], start_pos, target_pos)
                
                if fit < male_score:
                    female_score = male_score
                    female_pos = male_pos.copy()
                    male_score = fit
                    male_pos = population[i].copy()
                elif fit < female_score:
                    female_score = fit
                    female_pos = population[i].copy()

        # 3. 生成最终路径 (200点用于平滑跟踪)
        control_pts = male_pos.reshape((self.n_control, 2))
        all_pts = np.vstack([start_pos, control_pts, target_pos])
        self.planned_path = bezier_curve(all_pts, n_points=200)
        
        # 最终检查
        is_col, _ = self.check_path_collision(self.planned_path)
        if is_col:
            print("[Warning] MGJO finished but path still collides (Local Optima).")
        else:
            print("MGJO Planning Finished Successfully.")

        return self.planned_path

    def get_action(self, obs):
        """ 
        [完全参照 ABC 代码] Pure Pursuit 控制器 
        """
        if self.planned_path is None: return np.array([0.0, 0.0])
        
        curr_pos = obs[0:2]
        curr_yaw = math.atan2(obs[3], obs[2])
        
        # 距离检测
        dists = np.linalg.norm(self.planned_path - curr_pos, axis=1)
        min_idx = np.argmin(dists)
        dist_to_goal = np.linalg.norm(self.planned_path[-1] - curr_pos)
        
        # [死区逻辑]
        if dist_to_goal < 2.0: return np.array([0.0, 0.0])

        # 寻找前瞻点
        target_idx = min_idx
        for i in range(min_idx, len(self.planned_path)):
            if np.linalg.norm(self.planned_path[i] - curr_pos) > 3.0:
                target_idx = i
                break
        target_pt = self.planned_path[target_idx]
        
        # [终点锁定]
        if dist_to_goal < 6.0:
            target_pt = self.planned_path[-1]

        # 计算控制
        angle = math.atan2(target_pt[1] - curr_pos[1], target_pt[0] - curr_pos[0])
        alpha = (angle - curr_yaw + np.pi) % (2*np.pi) - np.pi
        
        v = 1.5
        w = 2.0 * alpha
        
        # 减速逻辑
        v = v * (1.0 - abs(alpha) / (np.pi / 2))
        if dist_to_goal < 8.0:
            v = v * (dist_to_goal / 8.0)
            v = max(v, 0.2)
            
        return np.array([np.clip(v, 0.0, 2.0), np.clip(w, -1.0, 1.0)])

# ==========================================
# 主程序 (Main Block)
# ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
    
#     # 1. 初始化
#     start = [10.0, 10.0]
#     goal = [90.0, 90.0]
#     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
#     # 2. 算法初始化
#     planner = MGJO_PathPlanner(env, n_control_points=7, max_iter=200, pop_size=60)
    
#     # 3. 规划并计时
#     print("--- Algorithm Evaluation Start ---")
#     obs, info = env.reset(seed=42)
#     start_time = time.time()
    
#     # 执行规划
#     path = planner.plan(info['agent_pos'], info['target_pos'])
#     plan_duration = time.time() - start_time
    
#     # 计算理论指标
#     planned_length = 0
#     planned_smoothness = 0
#     if path is not None:
#         diff = np.diff(path, axis=0)
#         planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
#         angles = np.arctan2(diff[:, 1], diff[:, 0])
#         angle_diffs = np.diff(angles)
#         angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#         planned_smoothness = np.sum(np.abs(angle_diffs))
        
#         # 显示规划路径 (绿色虚线)
#         if hasattr(env, 'set_planned_path'):
#             env.set_planned_path(path)
            
#     print(f"Planning Done in {plan_duration:.2f}s")
    
#     # 4. 执行跟踪
#     actual_trajectory = [info['agent_pos']]
#     success = False
#     step_count = 0
#     max_w_change = 0
#     last_w = 0
    
#     for i in range(2000): # Max steps
#         action = planner.get_action(obs)
        
#         max_w_change = max(max_w_change, abs(action[1] - last_w))
#         last_w = action[1]
        
#         obs, reward, terminated, truncated, info = env.step(action)
#         actual_trajectory.append(info['agent_pos'])
#         step_count += 1
        
#         env.render()
        
#         if terminated:
#             if reward > 0: 
#                 success = True
#                 if hasattr(env, 'save_render'): env.save_render("mgjo_result.png")
#             break
            
#     # 5. 性能指标统计 (参照 DLABC 打印格式)
#     actual_trajectory = np.array(actual_trajectory)
#     diff_act = np.diff(actual_trajectory, axis=0)
#     actual_length = np.sum(np.sqrt(np.sum(diff_act**2, axis=1)))
    
#     print("\n" + "="*50)
#     print("           ALGORITHM PERFORMANCE REPORT           ")
#     print("="*50)
#     print(f"Method:             MGJO-Obstacle-Aware")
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
        planner = MGJO_PathPlanner(env, n_control_points=7, max_iter=300, pop_size=60)
        
        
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
                    env.save_render("mgjo_result.png")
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
            with open("mgjo_log.md", "a", encoding="utf-8") as f:
                f.write(log_content)
        except Exception as e:
            print(f"写入日志文件失败: {e}")
        
        env.close()