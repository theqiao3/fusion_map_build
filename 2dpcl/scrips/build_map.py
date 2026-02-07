#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rospy
from visualization_msgs.msg import MarkerArray
from geometry_msgs.msg import Pose
import pickle
import os
from datetime import datetime

class TrajectoryRecorder:
    def __init__(self):
        # 存储轨迹数据 {timestamp: {id: pose}}
        self.trajectory_data = {}
        # 存储文件名（带时间戳）
        self.filename = f"trajectory_{datetime.now().strftime('%Y%m%d_%H%M%S')}.pkl"
        
        # ROS初始化
        rospy.init_node('trajectory_recorder', anonymous=True)
        self.sub = rospy.Subscriber('/trajectory_node_list', MarkerArray, self.callback)
        rospy.loginfo(f"Started recording trajectory to {self.filename}")

    def callback(self, msg):
        updated = False
        for marker in msg.markers:
            # 只处理Trajectory类型的Marker（根据ns字段过滤）
            if not marker.ns.startswith("Trajectory"):
                continue
                
            # 提取关键数据
            timestamp = marker.header.stamp.to_sec()  # 浮点数时间戳
            node_id = marker.id
            pose = marker.pose
            
            # 检查是否需要更新（新节点或修正后的位姿）
            if (timestamp not in self.trajectory_data or 
                node_id not in self.trajectory_data[timestamp] or 
                not self._compare_poses(pose, self.trajectory_data[timestamp][node_id])):
                
                if timestamp not in self.trajectory_data:
                    self.trajectory_data[timestamp] = {}
                self.trajectory_data[timestamp][node_id] = pose
                updated = True
                rospy.logdebug(f"Updated pose: t={timestamp:.3f}, id={node_id}")

        # 如果检测到更新，保存到文件
        if updated:
            self.save_to_file()

    def _compare_poses(self, pose1, pose2, tolerance=1e-5):
        """比较两个位姿是否近似相等"""
        p1 = pose1.position
        p2 = pose2.position
        o1 = pose1.orientation
        o2 = pose2.orientation
        return (abs(p1.x - p2.x) < tolerance and 
                abs(p1.y - p2.y) < tolerance and 
                abs(p1.z - p2.z) < tolerance and 
                abs(o1.x - o2.x) < tolerance and 
                abs(o1.y - o2.y) < tolerance and 
                abs(o1.z - o2.z) < tolerance and 
                abs(o1.w - o2.w) < tolerance)

    def save_to_file(self):
        """将数据保存到pickle文件"""
        with open(self.filename, 'wb') as f:
            pickle.dump(self.trajectory_data, f)
        rospy.loginfo(f"Saved {len(self.trajectory_data)} timestamps to {self.filename}")

    def run(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        recorder = TrajectoryRecorder()
        recorder.run()
    except rospy.ROSInterruptException:
        pass