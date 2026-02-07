#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_ros/point_cloud.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

// 相机内参

// const float fx = 586.79;
// const float fy = 584.39;
// const float cx = 316.41;
// const float cy = 241.98;

// const float fx = 611.45f;
// const float fy = 611.48f;
// const float cx = 433.21f;
// const float cy = 249.47f;

const float fx = 320;
const float fy = 320;
const float cx = 320.5;
const float cy = 240.5;

ros::Publisher pub_pointcloud;

void imageCallback(const sensor_msgs::ImageConstPtr& rgb_msg, const sensor_msgs::ImageConstPtr& depth_msg) {
    try {
        // 将ROS图像消息转换为OpenCV格式
        cv_bridge::CvImagePtr rgb_ptr = cv_bridge::toCvCopy(rgb_msg, sensor_msgs::image_encodings::BGR8);
        cv_bridge::CvImagePtr depth_ptr = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::TYPE_32FC1);

        // 提取边缘
        cv::Mat gray, edges;
        cv::cvtColor(rgb_ptr->image, gray, cv::COLOR_BGR2GRAY);
        cv::Canny(gray, edges, 100, 200);

        // 创建点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        cloud->header.frame_id = "camera"; // 替换为相机的坐标系
        // cloud->header.frame_id = "base_odom"; // 替换为相机的坐标系

        for (int v = 0; v < edges.rows; v++) {
            for (int u = 0; u < edges.cols; u++) {
                if (edges.at<uint8_t>(v, u) > 0) { // 边缘点
                    float z = depth_ptr->image.at<float>(v, u);
                    if (std::isnan(z) || z <= 0.0) continue; // 跳过无效深度值

                    // 使用相机模型计算3D坐标
                    float x = (u - cx) * z / fx;
                    float y = (v - cy) * z / fy;
 
                    // 添加点到点云
                    cloud->points.emplace_back(x, y, z);
                }
            }
        }

        // 发布点云
        pub_pointcloud.publish(cloud);
    } catch (const cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge exception: %s", e.what());
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "edge_pointcloud_node");
    ros::NodeHandle nh;

    // 创建同步订阅器
    // message_filters::Subscriber<sensor_msgs::Image> rgb_sub(nh, "/camera/rgb/image_raw", 1);
    // message_filters::Subscriber<sensor_msgs::Image> depth_sub(nh, "/camera/depth/image_raw", 1);
    // message_filters::Subscriber<sensor_msgs::Image> rgb_sub(nh, "//d400/color/image_raw", 1);
    // message_filters::Subscriber<sensor_msgs::Image> depth_sub(nh, "/d400/depth/image_raw", 1);
    message_filters::Subscriber<sensor_msgs::Image> rgb_sub(nh, "/camera/rgb/image_raw", 1);
    message_filters::Subscriber<sensor_msgs::Image> depth_sub(nh, "/camera/depth/image_raw", 1);
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> MySyncPolicy;
    message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(10), rgb_sub, depth_sub);
    sync.registerCallback(boost::bind(&imageCallback, _1, _2));

    // 发布器
    pub_pointcloud = nh.advertise<pcl::PointCloud<pcl::PointXYZ>>("/edge_pointcloud", 1);

    ros::spin();
    return 0;
}
