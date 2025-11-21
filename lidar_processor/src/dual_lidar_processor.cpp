#include <ros/ros.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Dense>
#include <memory>
#include <thread>
#include <mutex>
#include <queue>
#include <condition_variable>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>

class LidarProcessor
{
public:
    LidarProcessor(): nh_("~"), stop_thread_(false)
    {
        // 读取参数
        nh_.param("lidar1_blind_zone", blind1_, 0.5);
        nh_.param("lidar2_blind_zone", blind2_, 0.5);
        int queue_size; nh_.param("sync_queue_size", queue_size, 10);
        double sync_slop; nh_.param("sync_slop", sync_slop, 0.05);

        // subscribe
        sub_lidar1_sync_ = std::make_shared<message_filters::Subscriber<livox_ros_driver2::CustomMsg>>(nh_, "/livox/lidar", 1);
        sub_lidar2_sync_ = std::make_shared<message_filters::Subscriber<livox_ros_driver2::CustomMsg>>(nh_, "/livox/lidar_down", 1);

        sync_ = std::make_shared<message_filters::Synchronizer<MySyncPolicy>>(MySyncPolicy(queue_size), *sub_lidar1_sync_, *sub_lidar2_sync_);
        sync_->setMaxIntervalDuration(ros::Duration(sync_slop));
        sync_->registerCallback(boost::bind(&LidarProcessor::lidarSyncCallback, this, _1, _2));

        // subscribe odometry
        sub_odom_ = nh_.subscribe("/mavros/local_position/odom", 50, &LidarProcessor::odomCallback, this);

        // publishers
        pub_world1_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_world_1", 1);
        pub_world2_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_world_2", 1);
        pub_merged_ = nh_.advertise<sensor_msgs::PointCloud2>("/lidar_world_merged", 1);

        // load extrinsics
        loadFixExtrinsics();
        odom_received_ = false;

        // 启动点云处理线程
        worker_thread_ = std::thread(&LidarProcessor::processCloudsWorker, this);
    }

    ~LidarProcessor()
    {
        // 停止线程
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            stop_thread_ = true;
            queue_cond_.notify_all();
        }
        if(worker_thread_.joinable()) worker_thread_.join();
    }

private:
    ros::NodeHandle nh_;

    std::shared_ptr<message_filters::Subscriber<livox_ros_driver2::CustomMsg>> sub_lidar1_sync_;
    std::shared_ptr<message_filters::Subscriber<livox_ros_driver2::CustomMsg>> sub_lidar2_sync_;

    typedef message_filters::sync_policies::ApproximateTime<livox_ros_driver2::CustomMsg,
                                                            livox_ros_driver2::CustomMsg> MySyncPolicy;
    std::shared_ptr<message_filters::Synchronizer<MySyncPolicy>> sync_;

    ros::Subscriber sub_odom_;
    ros::Publisher pub_world1_;
    ros::Publisher pub_world2_;
    ros::Publisher pub_merged_;

    Eigen::Vector3d position_;
    Eigen::Quaterniond orientation_;
    bool odom_received_;

    Eigen::Matrix3d R_fix_lidar1_;
    Eigen::Vector3d t_fix_lidar1_;
    Eigen::Matrix3d R_fix_lidar2_;
    Eigen::Vector3d t_fix_lidar2_;

    double blind1_;
    double blind2_;

    struct CloudPair {
        livox_ros_driver2::CustomMsg::ConstPtr lidar1;
        livox_ros_driver2::CustomMsg::ConstPtr lidar2;
    };

    std::queue<CloudPair> cloud_queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cond_;
    std::thread worker_thread_;
    bool stop_thread_;

    void loadFixExtrinsics()
    {
        double r1,p1,y1,x1,y1_t,z1;
        double r2,p2,y2,x2,y2_t,z2;

        nh_.param("lidar1_fix/roll", r1, 0.0);
        nh_.param("lidar1_fix/pitch", p1, 0.0);
        nh_.param("lidar1_fix/yaw", y1, 0.0);
        nh_.param("lidar1_fix/x", x1, 0.0);
        nh_.param("lidar1_fix/y", y1_t, 0.0);
        nh_.param("lidar1_fix/z", z1, 0.0);

        nh_.param("lidar2_fix/roll", r2, 0.0);
        nh_.param("lidar2_fix/pitch", p2, 0.0);
        nh_.param("lidar2_fix/yaw", y2, 0.0);
        nh_.param("lidar2_fix/x", x2, 0.0);
        nh_.param("lidar2_fix/y", y2_t, 0.0);
        nh_.param("lidar2_fix/z", z2, 0.0);

        R_fix_lidar1_ = eulerToMatrix(r1,p1,y1); t_fix_lidar1_ = Eigen::Vector3d(x1,y1_t,z1);
        R_fix_lidar2_ = eulerToMatrix(r2,p2,y2); t_fix_lidar2_ = Eigen::Vector3d(x2,y2_t,z2);

        ROS_INFO("[LIDAR] Fix extrinsics loaded");
    }

    Eigen::Matrix3d eulerToMatrix(double roll,double pitch,double yaw)
    {
        Eigen::AngleAxisd rx(roll, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());
        return (rz*ry*rx).toRotationMatrix();
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        position_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
        orientation_.w() = msg->pose.pose.orientation.w;
        orientation_.x() = msg->pose.pose.orientation.x;
        orientation_.y() = msg->pose.pose.orientation.y;
        orientation_.z() = msg->pose.pose.orientation.z;
        odom_received_ = true;
    }

    void lidarSyncCallback(const livox_ros_driver2::CustomMsg::ConstPtr& msg1,
                           const livox_ros_driver2::CustomMsg::ConstPtr& msg2)
    {
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            cloud_queue_.push({msg1,msg2});
        }
        queue_cond_.notify_one();
    }

    void processCloudsWorker()
    {
        while (ros::ok())
        {
            CloudPair pair;
            {
                std::unique_lock<std::mutex> lock(queue_mutex_);
                queue_cond_.wait(lock, [this]{ return !cloud_queue_.empty() || stop_thread_; });
                if(stop_thread_) break;
                pair = cloud_queue_.front();
                cloud_queue_.pop();
            }

            if(!odom_received_) continue;

            auto cloud1 = convertCustomMsg(pair.lidar1);
            auto cloud2 = convertCustomMsg(pair.lidar2);

            Eigen::Matrix3d R_BW = orientation_.toRotationMatrix();
            Eigen::Vector3d t_BW = position_;

            auto cloud1_world = transformLidarToWorld(cloud1,R_fix_lidar1_,t_fix_lidar1_,R_BW,t_BW,blind1_);
            auto cloud2_world = transformLidarToWorld(cloud2,R_fix_lidar2_,t_fix_lidar2_,R_BW,t_BW,blind2_);

            publishCloud(cloud1_world,pub_world1_,pair.lidar1->header.stamp);
            publishCloud(cloud2_world,pub_world2_,pair.lidar2->header.stamp);

            *cloud1_world += *cloud2_world;
            ros::Time merged_stamp = std::max(pair.lidar1->header.stamp, pair.lidar2->header.stamp);
            publishCloud(cloud1_world,pub_merged_,merged_stamp);
        }
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr convertCustomMsg(const livox_ros_driver2::CustomMsg::ConstPtr& msg)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        cloud->reserve(msg->point_num);
        for(auto& pt: msg->points) cloud->push_back({pt.x, pt.y, pt.z});
        return cloud;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr transformLidarToWorld(const pcl::PointCloud<pcl::PointXYZ>::Ptr& in,
                                                               const Eigen::Matrix3d& R_LB,
                                                               const Eigen::Vector3d& t_LB,
                                                               const Eigen::Matrix3d& R_BW,
                                                               const Eigen::Vector3d& t_BW,
                                                               double blind)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>());
        out->reserve(in->size());
        for(auto& p: in->points)
        {
            Eigen::Vector3d p_b = R_LB * Eigen::Vector3d(p.x,p.y,p.z) + t_LB;
            if(p_b.norm() < blind) continue;
            Eigen::Vector3d p_w = R_BW*p_b + t_BW;
            out->push_back({p_w.x(), p_w.y(), p_w.z()});
        }
        return out;
    }

    void publishCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                      ros::Publisher& pub,
                      const ros::Time& stamp)
    {
        sensor_msgs::PointCloud2 msg;
        pcl::toROSMsg(*cloud,msg);
        msg.header.frame_id = "map";
        msg.header.stamp = stamp;
        pub.publish(msg);
    }
};

int main(int argc,char** argv)
{
    ros::init(argc,argv,"dual_lidar_processor");
    LidarProcessor node;
    ros::spin();
    return 0;
}




