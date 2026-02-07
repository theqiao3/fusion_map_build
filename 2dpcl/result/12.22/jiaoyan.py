import numpy as np

def load_ground_truth(file_path):
    """
    读取ground_truth4_f.txt文件，返回时间戳和位姿的列表。
    """
    timestamps = []
    positions = []
    with open(file_path, 'r') as f:
        for line in f:
            data = line.strip().split()
            timestamp = float(data[0])
            x, y, z = map(float, data[1:4])
            timestamps.append(timestamp)
            positions.append((x, y))
    return timestamps, positions

def load_matching_results(file_path):
    """
    读取matching_results_summary.txt文件，返回匹配结果字典。
    """
    matching_results = {}
    with open(file_path, 'r') as f:
        # 跳过文件头
        next(f)
        for line in f:
            parts = line.strip().split(', ')
            time_str = parts[0].split(': ')[1]
            orb_passed = parts[1].split(': ')[1] == 'Yes'
            final_result = parts[2].split(': ')[1] == 'Yes'
            matched_frame = None
            if final_result and len(parts) > 3:
                matched_frame = float(parts[3].split(': ')[1])
            matching_results[float(time_str)] = {'ORB_Passed': orb_passed, 'Final_Result': final_result, 'Matched_Frame': matched_frame}
    return matching_results

def interpolate_trajectory(timestamps, positions):
    """
    对轨迹数据进行插值，使得任意时间戳都可以找到对应位置。
    """
    timestamps = np.array(timestamps)
    positions = np.array(positions)
    
    def interpolate(time):
        x = np.interp(time, timestamps, positions[:, 0])
        y = np.interp(time, timestamps, positions[:, 1])
        return np.array([x, y])
    
    return interpolate

def analyze_loop_closure_errors(matching_results, interpolate_func):
    """
    对闭环检测成功的两帧进行空间位置校验并分析误差。
    """
    errors = []
    
    for current_time, result in matching_results.items():
        if result['Final_Result']:
            matched_time = result['Matched_Frame']
            # 获取两帧的插值位置
            pos1 = interpolate_func(current_time)
            pos2 = interpolate_func(matched_time)
            # 计算欧几里得距离误差
            error = np.linalg.norm(pos1 - pos2)
            errors.append(error)
    
    if not errors:
        print("No loop closure results to analyze.")
        return
    
    # 误差分析
    errors = np.array(errors)
    max_error = np.max(errors)
    min_error = np.min(errors)
    mean_error = np.mean(errors)
    variance = np.var(errors)
    
    print(f"Error Analysis:")
    print(f"  Maximum Error: {max_error:.6f} meters")
    print(f"  Minimum Error: {min_error:.6f} meters")
    print(f"  Mean Error:    {mean_error:.6f} meters")
    print(f"  Variance:      {variance:.6f}")
    
    return errors, max_error, min_error, mean_error, variance

if __name__ == '__main__':
    # 文件路径
    ground_truth_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/groundtruth1.txt'
    matching_results_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/matching_results_summary_3.txt'
    
    # 加载数据
    timestamps, positions = load_ground_truth(ground_truth_path)
    matching_results = load_matching_results(matching_results_path)
    
    # 创建轨迹插值函数
    interpolate_func = interpolate_trajectory(timestamps, positions)
    
    # 分析闭环检测的空间位置误差
    analyze_loop_closure_errors(matching_results, interpolate_func)

