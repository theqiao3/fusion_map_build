#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/transforms.h> // 用于点云变换
#include <pcl/filters/statistical_outlier_removal.h>  // 离群点剔除
#include <pcl/filters/passthrough.h>  // 直通滤波
#include <Eigen/Dense> // 用于矩阵运算

class PointCloudProcessor {
public:
    PointCloudProcessor() : nh_("~") {
        cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/processed_point_cloud", 1);
        cloud_sub_ = nh_.subscribe("/edge_pointcloud", 1, &PointCloudProcessor::pointCloudCallback, this);
    }

    // 回调函数，接收并处理点云
    void pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*cloud_msg, *cloud);

        // 创建旋转矩阵
        Eigen::Affine3f transform = Eigen::Affine3f::Identity();
        transform.rotate(Eigen::AngleAxisf(-M_PI / 2, Eigen::Vector3f::UnitZ()));
        transform.rotate(Eigen::AngleAxisf(-M_PI / 2, Eigen::Vector3f::UnitX()));
        
        // 应用旋转变换到点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::transformPointCloud(*cloud, *transformed_cloud, transform);

        // 坐标系转换 (从相机坐标系到激光雷达坐标系)
        Eigen::Affine3f camera_to_lidar_transform = Eigen::Affine3f::Identity();
        camera_to_lidar_transform.translation() << 0.08, 0, 0.1075;  // 更新相机到激光雷达的平移
        // camera_to_lidar_transform.translation() << 0.101, 0.0, 0.056;  // 更新相机到激光雷达的平移
        // camera_to_lidar_transform.translation() << -0.080, 0.000, 0.050; 
        pcl::transformPointCloud(*transformed_cloud, *transformed_cloud, camera_to_lidar_transform);

        // **直通滤波** 在离群点剔除之后
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(transformed_cloud);
        pass.setFilterFieldName("z");  // 选择对Z轴进行过滤
        pass.setFilterLimits(0.03, 3.5);  // 保留指定范围内的点
        pass.filter(*filtered_cloud);  // 输出过滤后的点云

        // 转换为ROS消息
        sensor_msgs::PointCloud2 output_msg;
        pcl::toROSMsg(*filtered_cloud, output_msg);
        output_msg.header.frame_id = "camera";  // 修改参考坐标系
        // output_msg.header.frame_id = "base_odom";  // 修改参考坐标系
        output_msg.header.stamp = ros::Time::now();

        // 发布处理后的点云
        cloud_pub_.publish(output_msg);
    }

private:
    ros::NodeHandle nh_;
    ros::Publisher cloud_pub_;
    ros::Subscriber cloud_sub_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pointcloud_processor");
    PointCloudProcessor processor;
    ros::spin();
    return 0;
}
