import matplotlib.pyplot as plt
import numpy as np
from sklearn.metrics import confusion_matrix, ConfusionMatrixDisplay
from scipy.spatial.distance import euclidean
from scipy.spatial import KDTree
def load_ground_truth(file_path):
    """
    读取地面真实轨迹文件，返回时间戳和位姿的列表。
    文件格式假设每行包含：timestamp x y z
    """
    timestamps = []
    positions = []
    with open(file_path, 'r') as f:
        for line in f:
            data = line.strip().split()
            if len(data) < 4:
                continue  # 跳过不完整的行
            timestamp = float(data[0])
            x, y, z = map(float, data[1:4])
            timestamps.append(timestamp)
            positions.append((x, y))
    return timestamps, positions

def load_matching_results(file_path):
    """
    读取闭环检测结果文件，返回匹配结果字典。
    文件格式假设每行包含：Time: <timestamp>, ORB_Passed: <Yes/No>, Final_Result: <Yes/No>, [Matched_Frame: <value>]
    """
    matching_results = {}
    with open(file_path, 'r') as f:
        # 跳过文件头
        next(f)
        for line in f:
            parts = line.strip().split(', ')
            if len(parts) < 3:
                continue  # 跳过不完整的行
            time_str = parts[0].split(': ')[1]
            orb_passed = parts[1].split(': ')[1] == 'Yes'
            final_result = parts[2].split(': ')[1] == 'Yes'
            matched_frame = None
            if final_result and len(parts) > 3:
                matched_frame = float(parts[3].split(': ')[1])
            matching_results[float(time_str)] = {
                'ORB_Passed': orb_passed,
                'Final_Result': final_result,
                'Matched_Frame': matched_frame
            }
    return matching_results

def interpolate_trajectory(timestamps, positions, matching_results):
    """
    对轨迹数据进行插值，使得轨迹包含所有闭环检测结果的时间戳。
    """
    # 提取闭环检测结果中的所有时间戳
    matching_timestamps = sorted(matching_results.keys())
    
    # 合并轨迹和检测时间戳并去重
    all_timestamps = sorted(set(timestamps + matching_timestamps))
    
    # 将轨迹点转换为numpy数组以便插值
    timestamps_np = np.array(timestamps)
    positions_np = np.array(positions)
    
    # 对x和y进行线性插值
    x_interp = np.interp(all_timestamps, timestamps_np, positions_np[:, 0])
    y_interp = np.interp(all_timestamps, timestamps_np, positions_np[:, 1])
    
    # 返回插值后的时间戳和轨迹点
    interpolated_positions = list(zip(x_interp, y_interp))
    return all_timestamps, interpolated_positions


def detect_ground_truth_loop_closures(timestamps, positions, distance_threshold=5.0, time_window=500):
    """
    基于地面真实轨迹，检测闭环事件。
    使用KD树加速，返回闭环发生的时间戳列表。
    """
    loop_closures = []
    # 构建KDTree以加速最近邻搜索
    tree = KDTree(positions)

    for i in range(len(positions)):
        if i <= time_window:
            continue
        
        # 查找距离小于阈值的点
        indices = tree.query_ball_point(positions[i], distance_threshold)
        for j in indices:
            if j < i - time_window:  # 只考虑时间窗口之前的点
                loop_closures.append(timestamps[i])
                break  # 一个点只记录一次闭环
    return loop_closures
def match_detections_to_ground_truth(detected, ground_truth, time_threshold=2.0):
    """
    将检测到的闭环与地面真实闭环进行匹配。
    
    Parameters:
    - detected: 检测到的闭环时间戳列表
    - ground_truth: 地面真实闭环时间戳列表
    - time_threshold: 时间匹配的阈值（秒）
    
    返回:
    - TP: 真阳性数量
    - FP: 假阳性数量
    """
    TP = 0
    FP = 0
    matched_gt = set()
    
    for det in detected:
        match_found = False
        for idx, gt in enumerate(ground_truth):
            if idx in matched_gt:
                continue  # 已经匹配过的地面真实闭环不再重复匹配
            if abs(det - gt) <= time_threshold:
                TP += 1
                matched_gt.add(idx)
                match_found = True
                break
        if not match_found:
            FP += 1
    
    return TP, FP

def generate_confusion_matrix(TP, FP):
    """
    生成并可视化混淆矩阵，仅包含TP和FP。
    
    混淆矩阵定义：
                Predicted Positive    Predicted Negative
    Actual Positive        TP                     0
    Actual Negative        FP                     0
    """
    # 定义混淆矩阵的四个元素
    # 真阳性 (TP), 假阳性 (FP)
    # 假阴性 (FN)=0, 真阴性 (TN)=0
    cm_display = np.array([[TP, 0],
                           [FP, 0]])
    
    # 可视化混淆矩阵
    disp = ConfusionMatrixDisplay(confusion_matrix=cm_display, display_labels=['Loop Closure', 'No Loop Closure'])
    
    disp.plot(cmap=plt.cm.Blues, values_format='d')
    plt.title('Confusion Matrix for Loop Closure Detection')
    plt.show()

if __name__ == '__main__':
    # 文件路径（请根据实际路径修改）
    ground_truth_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/pipei_gt.txt'
    matching_results_path = '/home/qxb/map/ros_pcl_test/src/2dpcl/result/pipei_bh_orb_cdqh_surf.txt'
  
    # 加载数据
    print("加载地面真实轨迹数据...")
    timestamps, positions = load_ground_truth(ground_truth_path)
    print(f"加载完成，共 {len(timestamps)} 个轨迹点。")
    print("加载闭环检测结果数据...")
    matching_results = load_matching_results(matching_results_path)
    print(f"加载完成，共 {len(matching_results)} 个检测结果。")
    
    # 插值轨迹
    print("进行轨迹插值...")
    interpolated_timestamps, interpolated_positions = interpolate_trajectory(timestamps, positions, matching_results)
    print(f"插值完成，共 {len(interpolated_timestamps)} 个插值点。")
    
    # 检测地面真实闭环
    print("检测地面真实闭环点...")
    ground_truth_loops = detect_ground_truth_loop_closures(
        interpolated_timestamps,
        interpolated_positions,
        distance_threshold=5.0,  # 根据实际情况调整
        time_window=500  # 根据实际情况调整
    )
    print(f"地面真实闭环点数量: {len(ground_truth_loops)}")
    #print(ground_truth_loops)
    # 提取检测到的闭环（Final_Result为True的时间戳）
    detected_loops = [t for t, res in matching_results.items() if res['Final_Result']]
    print(f"检测到的闭环点数量: {len(detected_loops)}")
    
    # 对比并生成TP和FP
    print("匹配检测结果与地面真实闭环点...")
    TP, FP = match_detections_to_ground_truth(
        detected_loops,
        ground_truth_loops,
        time_threshold=4.0  # 根据实际情况调整
    )
    print(f"真阳性 (TP): {TP}")
    print(f"假阳性 (FP): {FP}")
    
    # 生成并可视化混淆矩阵
    print("生成并可视化混淆矩阵...")
    generate_confusion_matrix(TP, FP)

