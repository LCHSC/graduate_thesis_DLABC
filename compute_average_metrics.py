import re
import os

def analyze_and_summarize_logs(input_md_path, output_md_path):
    """
    读取日志文件，计算平均指标和成功率，并追加写入到指定的输出文件中。
    
    :param input_md_path: 输入的包含 50 次记录的 .md 文件路径
    :param output_md_path: 结果输出的 .md 文件路径 (将采用追加模式)
    """
    # 1. 检查输入文件是否存在
    if not os.path.exists(input_md_path):
        print(f"❌ 错误: 找不到输入文件 '{input_md_path}'")
        return

    # 2. 读取输入文件内容
    with open(input_md_path, 'r', encoding='utf-8') as f:
        content = f.read()

    # 3. 按 "### 第 X 次记录" 分割文件区块
    # 使用正则表达式以匹配所有记录块，忽略最前面的表头部分
    blocks = re.split(r'### 第 \d+ 次记录', content)[1:]
    total_runs = len(blocks)
    
    if total_runs == 0:
        print("⚠️ 未在文件中找到任何符合格式的实验记录。")
        return

    success_count = 0
    # 用于存储所有成功记录的指标数据
    metrics = {
        'plan_time': [],
        'steps': [],
        'plan_len': [],
        'actual_len': [],
        'track_err': [],
        'smoothness': [],
        'max_dw': []
    }

    # 4. 遍历每一个记录块，提取数据
    for block in blocks:
        # 提取状态 (SUCCESS 还是 FAILURE)
        status_match = re.search(r'Status:\s+(SUCCESS|FAILURE)', block)
        if not status_match:
            continue
            
        is_success = status_match.group(1) == 'SUCCESS'
        if is_success:
            success_count += 1
            
            # 为了保证数据的科学性，通常只对“成功”的记录进行指标的平均值计算
            # 否则失败时的 0 长度或截断步数会严重拉低平均值
            plan_time = re.search(r'Planning Time:\s+([\d.]+)', block)
            steps = re.search(r'Steps Taken:\s+([\d.]+)', block)
            plan_len = re.search(r'Planned Length:\s+([\d.]+)', block)
            actual_len = re.search(r'Actual Length:\s+([\d.]+)', block)
            track_err = re.search(r'Tracking Err \(Len\):\s+([\d.]+)', block)
            smoothness = re.search(r'Path Smoothness:\s+([\d.]+)', block)
            max_dw = re.search(r'Max Control dW:\s+([\d.]+)', block)

            if plan_time: metrics['plan_time'].append(float(plan_time.group(1)))
            if steps: metrics['steps'].append(float(steps.group(1)))
            if plan_len: metrics['plan_len'].append(float(plan_len.group(1)))
            if actual_len: metrics['actual_len'].append(float(actual_len.group(1)))
            if track_err: metrics['track_err'].append(float(track_err.group(1)))
            if smoothness: metrics['smoothness'].append(float(smoothness.group(1)))
            if max_dw: metrics['max_dw'].append(float(max_dw.group(1)))

    # 5. 计算总体统计数据
    success_rate = (success_count / total_runs) * 100
    
    # 辅助函数：安全计算平均值
    def get_avg(lst):
        return sum(lst) / len(lst) if lst else 0.0

    avg_plan_time = get_avg(metrics['plan_time'])
    avg_steps = get_avg(metrics['steps'])
    avg_plan_len = get_avg(metrics['plan_len'])
    avg_actual_len = get_avg(metrics['actual_len'])
    avg_track_err = get_avg(metrics['track_err'])
    avg_smoothness = get_avg(metrics['smoothness'])
    avg_max_dw = get_avg(metrics['max_dw'])

    # 6. 构建要写入和打印的报告字符串
    summary_content = f"""
### 📊 批量实验统计结果汇总 (综合 {total_runs} 次实验)
==================================================
总实验次数:         {total_runs}
成功到达终点次数:   {success_count}
算法避障/规划成功率: {success_rate:.2f} %
--------------------------------------------------
平均规划耗时:       {avg_plan_time:.4f} s
平均执行步数:       {avg_steps:.1f}
平均规划路径长度:   {avg_plan_len:.2f} m
平均实际执行长度:   {avg_actual_len:.2f} m
平均跟踪误差(长度): {avg_track_err:.2f} m
平均路径平滑度:     {avg_smoothness:.4f} (越低越平滑)
平均最大角加速度:   {avg_max_dw:.4f} rad/s^2
==================================================
"""

    # 7. 在终端打印结果
    print(summary_content)

    # 8. 以 "a" (追加) 模式写入目标文件
    try:
        with open(output_md_path, 'a', encoding='utf-8') as out_f:
            out_f.write("\n" + summary_content + "\n")
        print(f"✅ 统计结果已成功追加写入到文件: '{output_md_path}'")
    except Exception as e:
        print(f"❌ 写入文件时发生错误: {e}")

# ==========================================
# 运行入口
# ==========================================
if __name__ == "__main__":
    # 在这里指定您的输入和输出文件路径
    INPUT_FILE = "logs/map_3/pso_log.md"          # 包含 50 次结果的输入文件
    OUTPUT_FILE = "logs/map_3/metrics_average_map3.md"     # 您想把结果追加写入的文件 (如果没有会自动创建)
    
    # 如果输出文件和输入文件是同一个，脚本会直接把统计结果追加在日志的最后面！
    # OUTPUT_FILE = "dlabc_log.md" 
    
    analyze_and_summarize_logs(INPUT_FILE, OUTPUT_FILE)