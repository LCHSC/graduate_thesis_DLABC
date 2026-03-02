import numpy as np
import math
import copy
import time

# ==========================================
# 工具函数
# ==========================================
def bezier_curve(control_points, n_points=500): 
    """
    根据控制点生成贝塞尔曲线
    :param control_points: shape (N, 2) 控制点坐标
    :param n_points: 采样点数，增加到500以确保碰撞检测的精度
    :return: shape (n_points, 2) 曲线上的点
    """
    n = len(control_points) - 1
    t = np.linspace(0, 1, n_points)
    curve = np.zeros((n_points, 2))
    
    for i in range(n + 1):
        # 计算伯恩斯坦基函数
        binom = math.factorial(n) / (math.factorial(i) * math.factorial(n - i))
        bernstein = binom * (t ** i) * ((1 - t) ** (n - i))
        curve += np.outer(bernstein, control_points[i])
        
    return curve

class PSOBezierPlanner:
    """
    Benchmark Algorithm: PSO-Bezier
    基准算法：粒子群优化贝塞尔曲线规划
    """

    def __init__(self, env, n_control_points=6, max_iter=200, swarm_size=100):
        self.env = env
        self.map_matrix = env.map_matrix
        self.width = env.width
        self.height = env.height
        
        # 安全半径：用于碰撞检测时的安全余量
        self.agent_radius = 1.5 
        
        self.n_control = n_control_points  
        self.dim = self.n_control * 2 
        
        # PSO 参数
        self.max_iter = max_iter
        self.swarm_size = swarm_size
        self.w = 0.9      # 惯性权重：较大值有利于全局搜索
        self.c1 = 2.0     # 认知因子：个体经验的影响
        self.c2 = 2.0     # 社会因子：群体经验的影响
        
        self.planned_path = None 

    def check_collision_with_clearance(self, path_points):
        """
        带有安全裕度的碰撞检测
        :param path_points: 路径点集
        :return: valid (bool 是否有效), cost (float 碰撞惩罚值)
        """
        cost = 0
        valid = True
        max_r, max_c = self.map_matrix.shape
        # 计算检测范围的像素格数
        check_range = int(np.ceil(self.agent_radius))
        
        for p in path_points:
            px, py = p[0], p[1]
            
            # 越界检测：如果超出地图边界，给予惩罚
            if px < self.agent_radius or px >= self.width - self.agent_radius or \
               py < self.agent_radius or py >= self.height - self.agent_radius:
                cost += 10000
                valid = False
                continue
                
            ix, iy = int(px), int(py)
            # 确定局部检测区域
            r_start = max(0, ix - check_range)
            r_end = min(max_r, ix + check_range + 1)
            c_start = max(0, iy - check_range)
            c_end = min(max_c, iy + check_range + 1)
            
            # 检测该区域内是否有障碍物
            local_map = self.map_matrix[r_start:r_end, c_start:c_end]
            if np.sum(local_map) > 0:
                cost += 100 
                valid = False
                
        return valid, cost

    def calculate_curvature(self, path):
        """计算路径的累积曲率（平滑度指标）"""
        if len(path) < 3: return 0
        diffs = np.diff(path, axis=0)
        angles = np.arctan2(diffs[:, 1], diffs[:, 0])
        angle_diffs = np.diff(angles)
        # 角度归一化到 [-pi, pi]
        angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
        return np.sum(np.abs(angle_diffs))

    def calculate_fitness(self, position, start_pos, target_pos):
        """
        计算粒子的适应度
        适应度函数综合考虑了：碰撞情况、路径平滑度、路径长度
        """
        # 1. 解码控制点：将一维的粒子位置重塑为二维坐标
        intermediate_points = position.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate_points, target_pos])
        
        # 2. 生成路径 (点数更多以保证检测精度)
        path = bezier_curve(all_controls, n_points=500)
        
        # 3. 计算指标
        diff = np.diff(path, axis=0)
        length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
        
        # [关键修改] 调用碰撞检测
        is_valid, collision_cost = self.check_collision_with_clearance(path)
        curvature_cost = self.calculate_curvature(path)
        
        # 4. 计算最终适应度
        if not is_valid:
            # 碰撞模式：给予极大的惩罚，包括基础惩罚+碰撞代价+部分长度代价
            fitness = 1e7 + collision_cost + length * 0.05
        else:
            # 无碰撞模式：
            # 1. 降低长度的权重 (1.0 -> 0.1): 算法不在乎路径是否绕路
            # 2. 增加平滑度权重 (20.0 -> 100.0): 算法极度追求平滑
            fitness = length * 0.05 + curvature_cost * 100.0
            
        return fitness, path

    def plan(self, start_pos, target_pos):
        """ 执行 PSO 规划 """
        print(f"Baseline: Starting PSO-Bezier Planning...")
        
        # --- 初始化种群 ---
        # 随机初始化粒子位置在整个地图范围内
        particles_pos = np.random.uniform(0, 100, (self.swarm_size, self.dim))
        
        # 随机初始化粒子速度
        particles_vel = np.random.uniform(-5, 5, (self.swarm_size, self.dim))
        
        # 初始化个体最优 (pbest)
        pbest_pos = particles_pos.copy()
        pbest_val = np.full(self.swarm_size, float('inf'))
        
        # 初始化全局最优 (gbest)
        gbest_pos = np.zeros(self.dim)
        gbest_val = float('inf')
        
        # 初始评估
        for i in range(self.swarm_size):
            fit, _ = self.calculate_fitness(particles_pos[i], start_pos, target_pos)
            pbest_val[i] = fit
            if fit < gbest_val:
                gbest_val = fit
                gbest_pos = particles_pos[i].copy()
                
        # --- PSO 主循环 ---
        for t in range(self.max_iter):
            # 线性递减权重策略：随着迭代进行，减小惯性权重，增强局部搜索能力
            w = self.w - (self.w - 0.4) * (t / self.max_iter)
            
            for i in range(self.swarm_size):
                r1 = np.random.rand(self.dim)
                r2 = np.random.rand(self.dim)
                
                # 更新速度：惯性 + 个体认知 + 社会经验
                particles_vel[i] = (w * particles_vel[i] + 
                                    self.c1 * r1 * (pbest_pos[i] - particles_pos[i]) + 
                                    self.c2 * r2 * (gbest_pos - particles_pos[i]))
                
                # 速度限制
                particles_vel[i] = np.clip(particles_vel[i], -10, 10)
                
                # 更新位置
                particles_pos[i] += particles_vel[i]
                # 位置限制在地图范围内
                particles_pos[i] = np.clip(particles_pos[i], 0, 100)
                
                # 计算新位置的适应度
                fit, _ = self.calculate_fitness(particles_pos[i], start_pos, target_pos)
                
                # 更新个体最优
                if fit < pbest_val[i]:
                    pbest_val[i] = fit
                    pbest_pos[i] = particles_pos[i].copy()
                    
                    # 更新全局最优
                    if fit < gbest_val:
                        gbest_val = fit
                        gbest_pos = particles_pos[i].copy()
            
            # 打印进度
            if (t+1) % 20 == 0:
                print(f"PSO Iter {t+1}/{self.max_iter}, Current Best Fitness: {gbest_val:.2f}")

        # 生成最终路径
        _, final_path = self.calculate_fitness(gbest_pos, start_pos, target_pos)
        
        # 再次生成用于跟踪的高分辨率路径
        intermediate = gbest_pos.reshape((self.n_control, 2))
        all_controls = np.vstack([start_pos, intermediate, target_pos])
        self.planned_path = bezier_curve(all_controls, n_points=500)
        
        return self.planned_path

    def get_action(self, obs):
        """
        路径跟踪控制器
        """
        if self.planned_path is None:
            return np.array([0.0, 0.0])
            
        current_pos = obs[0:2]
        current_yaw = math.atan2(obs[3], obs[2])
        
        # 计算到终点的距离
        dist_to_goal = np.linalg.norm(self.planned_path[-1] - current_pos)
        
        # 接近终点时的逻辑
        if dist_to_goal < 5.0:
            target_pt = self.planned_path[-1]
            angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
            alpha = angle_to_target - current_yaw
            alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
            
            # 到达判定
            if dist_to_goal < 2.0:
                return np.array([0.0, 0.0])
            
            # 减速
            base_v = 0.8
            v = base_v * (1.0 - abs(alpha) / np.pi) 
            v = max(v, 0.4) 
            
            # 细微调整转向
            if abs(alpha) < 0.2:
                w = 0.0
            else:
                kp_w = 2.0 
                w = kp_w * alpha
                w = np.clip(w, -1.0, 1.0)
            return np.array([v, w])

        # 正常跟踪逻辑
        dists = np.linalg.norm(self.planned_path - current_pos, axis=1)
        min_idx = np.argmin(dists)
        
        lookahead_dist = 4.0
        target_idx = min_idx
        # 搜索前瞻点
        for i in range(min_idx, len(self.planned_path)):
            if np.linalg.norm(self.planned_path[i] - current_pos) > lookahead_dist:
                target_idx = i
                break
        target_pt = self.planned_path[target_idx]
        
        angle_to_target = math.atan2(target_pt[1] - current_pos[1], target_pt[0] - current_pos[0])
        alpha = angle_to_target - current_yaw
        alpha = (alpha + np.pi) % (2 * np.pi) - np.pi
        
        kp_w = 3.0
        w = kp_w * alpha
        v = 1.5 * (1.0 - abs(alpha) / (np.pi / 2))
        v = np.clip(v, 0.3, 1.5)
        
        return np.array([v, w])

# ==========================================
# 主程序
# ==========================================
# if __name__ == "__main__":
#     from certain_env_v2 import ComplexPathPlanningEnv
    
#     start = [10.0, 10.0]
#     goal = [90.0, 90.0]
#     env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
    
#     # [修改 5] 参数设置：增加迭代次数和种群规模，增加控制点数量以增加路径复杂度
#     pso_planner = PSOBezierPlanner(
#         env, 
#         n_control_points=10,  # 更多的控制点 = 更多可能的弯曲 = 可能更长的路径
#         max_iter=100,         # 增加迭代次数 -> 增加时间
#         swarm_size=100        # 增加种群规模 -> 大幅增加时间
#     )
    
#     print("--- Algorithm Evaluation Start ---")
#     obs, info = env.reset(seed=42)
    
#     start_time = time.time()
#     path = pso_planner.plan(info['agent_pos'], info['target_pos'])
#     plan_duration = time.time() - start_time
    
#     # 计算指标
#     diff = np.diff(path, axis=0)
#     planned_length = np.sum(np.sqrt(np.sum(diff**2, axis=1)))
    
#     angles = np.arctan2(diff[:, 1], diff[:, 0])
#     angle_diffs = np.diff(angles)
#     angle_diffs = (angle_diffs + np.pi) % (2 * np.pi) - np.pi
#     planned_smoothness = np.sum(np.abs(angle_diffs))
    
#     # 跟踪执行
#     actual_trajectory = [info['agent_pos']]
#     success = False
#     step_count = 0
#     max_w_change = 0
#     last_w = 0

#     if path is not None and hasattr(env, 'set_planned_path'):
#         env.set_planned_path(path)
    
#     for i in range(1000):
#         action = pso_planner.get_action(obs)
#         max_w_change = max(max_w_change, abs(action[1] - last_w))
#         last_w = action[1]
        
#         obs, reward, terminated, truncated, info = env.step(action)
#         actual_trajectory.append(info['agent_pos'])
#         step_count += 1
        
#         env.render()
        
#         if terminated:
#             if reward > 0: 
#                 success = True
#                 env.save_render("pso_result.png")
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
#     print("-" * 50)
#     print(f"Path Smoothness:    {planned_smoothness:.4f}")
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

        # map2 multi_chamber
        # start = [60.0, 10.0]
        # goal = [22.0, 77.0]

        # map3
        start = [8.0, 8.0]
        goal = [90.0, 90.0]

        # env = ComplexPathPlanningEnv(render_mode="human", start_pos=start, target_pos=goal)
        env = ComplexPathPlanningEnv(render_mode=None, start_pos=start, target_pos=goal)
        # env = ComplexPathPlanningEnv(render_mode="human")
        # planner = DLABC_PathPlanner(env, n_control_points=7, max_iter=80, colony_size=40)
        planner = PSOBezierPlanner(
            env, 
            n_control_points=10,  # 更多的控制点 = 更多可能的弯曲 = 可能更长的路径
            max_iter=50,         # 增加迭代次数 -> 增加时间
            swarm_size=100        # 增加种群规模 -> 大幅增加时间
        )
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
                    env.save_render("pso_result.png")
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
            with open("pso_log.md", "a", encoding="utf-8") as f:
                f.write(log_content)
        except Exception as e:
            print(f"写入日志文件失败: {e}")
        
        env.close()