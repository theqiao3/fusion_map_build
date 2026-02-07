import matplotlib.pyplot as plt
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

def interpolate_trajectory(timestamps, positions, matching_results):
    """
    对轨迹数据进行插值，使得轨迹包含所有匹配点的时间戳。
    """
    # 提取匹配结果中的所有时间戳
    matching_timestamps = sorted(matching_results.keys())
    
    # 合并轨迹和匹配时间戳并去重
    all_timestamps = sorted(set(timestamps + matching_timestamps))
    
    # 将轨迹点转换为numpy数组以便插值
    timestamps = np.array(timestamps)
    positions = np.array(positions)
    
    # 对x和y进行线性插值
    x_interp = np.interp(all_timestamps, timestamps, positions[:, 0])
    y_interp = np.interp(all_timestamps, timestamps, positions[:, 1])
    
    # 返回插值后的时间戳和轨迹点
    interpolated_positions = list(zip(x_interp, y_interp))
    return all_timestamps, interpolated_positions

def visualize_trajectory_with_matching(timestamps, positions, matching_results):
    """
    可视化轨迹，同时标记ORB Passed和Final Result的结果。
    """
    # 提取轨迹
    x_coords = [pos[0] for pos in positions]
    y_coords = [pos[1] for pos in positions]
    
    # 区分类别
    orb_passed_indices = []
    final_result_indices = []
    for i, t in enumerate(timestamps):
        if t in matching_results:
            if matching_results[t]['ORB_Passed']:
                orb_passed_indices.append(i)
            if matching_results[t]['Final_Result']:
                final_result_indices.append(i)
    
    # 绘制轨迹
    plt.figure(figsize=(10, 8))
    plt.plot(x_coords, y_coords, label='Trajectory', color='black', linewidth=1.5)
    
    # 标记ORB Passed的点
    plt.scatter([x_coords[i] for i in orb_passed_indices], 
                [y_coords[i] for i in orb_passed_indices], 
                label='DBOW Passed', color='blue', marker='o', s=20)
    
    # 标记Final Result的点
    plt.scatter([x_coords[i] for i in final_result_indices], 
                [y_coords[i] for i in final_result_indices], 
                label='Final Result', color='red', marker='*', s=15)
    
    plt.title('Trajectory with Matching Results')
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    plt.legend()
    plt.grid(True)
    plt.axis('equal')
    plt.show()

if __name__ == '__main__':
    # 文件路径
    ground_truth_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/pipei_gt.txt'
    matching_results_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/pipei_bh_orb_cdqh_surf.txt'
    #ground_truth_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/pipei_gt.txt'
    #matching_results_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/pipei_bh.txt'
    #ground_truth_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/ground_truth4_3.txt'
    #matching_results_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/matching_results_summary_4.txt'
    #ground_truth_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/ground_truth4_2.txt'
    #matching_results_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/matching_results_summary_3.txt'
    #ground_truth_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/ground_truth4_f.txt'
    #matching_results_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/matching_results_summary.txt'
    # 加载数据
    timestamps, positions = load_ground_truth(ground_truth_path)
    matching_results = load_matching_results(matching_results_path)
    
    # 插值轨迹
    interpolated_timestamps, interpolated_positions = interpolate_trajectory(timestamps, positions, matching_results)
    
    # 可视化轨迹与匹配结果
    visualize_trajectory_with_matching(interpolated_timestamps, interpolated_positions, matching_results)

