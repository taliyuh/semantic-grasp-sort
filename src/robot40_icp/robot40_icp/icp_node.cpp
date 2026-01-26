#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "robot40_sam/msg/object_mask.hpp"
#include "cv_bridge/cv_bridge.h"
#include "opencv2/opencv.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/centroid.h>
#include <pcl/common/transforms.h>
#include <pcl/io/vtk_lib_io.h>
#include <pcl/filters/filter.h>

#include <map>
#include <string>
#include <algorithm>

class ICPNode : public rclcpp::Node
{
public:
    ICPNode() : Node("icp_node")
    {
        rclcpp::QoS qos_profile(10);
        qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);

        subscriber_points_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/azure_wrist/points", qos_profile, 
            std::bind(&ICPNode::point_callback, this, std::placeholders::_1));

        subscriber_object_mask_ = this->create_subscription<robot40_sam::msg::ObjectMask>(
            "/object_mask", 10, 
            std::bind(&ICPNode::object_mask_callback, this, std::placeholders::_1));

        publisher_marker_array_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/object_markers", 10);
        
        // the transient local qos keeps messages available after node shutdown for the manipulation node
        rclcpp::QoS pose_qos(10);
        pose_qos.transient_local();
        publisher_poses_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/object_poses", pose_qos);

        this->declare_parameter("mesh_path", "src/robot40_description/meshes/");
        mesh_path_ = this->get_parameter("mesh_path").as_string();
        
        // scaling the meshes from blender
        mesh_in_mm_ = false;
        mesh_scale_ = 0.001;
        marker_scale_ = 0.001;  // 3d meshes: 60m in blender -> 0.06m = 6cm

        fixed_frame_ = "azure_rgb";  // camera frame

        RCLCPP_INFO(this->get_logger(), "ICP Node ready (no table estimation, absolute positioning)");
    }

private:
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_marker_array_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_poses_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscriber_points_;
    rclcpp::Subscription<robot40_sam::msg::ObjectMask>::SharedPtr subscriber_object_mask_;
    
    std::string mesh_path_;
    std::string fixed_frame_;
    double mesh_scale_;
    double marker_scale_;
    bool mesh_in_mm_;
    
    sensor_msgs::msg::PointCloud2::SharedPtr latest_cloud_;
    std::mutex data_mutex_;
    std::map<std::string, pcl::PointCloud<pcl::PointXYZ>::Ptr> mesh_cache_;
    std::map<std::string, visualization_msgs::msg::Marker> active_markers_;
    int marker_id_counter_ = 0;

    void point_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_cloud_ = msg;
    }
    
    void object_mask_callback(const robot40_sam::msg::ObjectMask::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!latest_cloud_) {
            RCLCPP_WARN(this->get_logger(), "No point cloud available yet");
            return;
        }

        std::string object_name = msg->object_name;
        RCLCPP_INFO(this->get_logger(), "Processing object: %s", object_name.c_str());

        pcl::PointCloud<pcl::PointXYZ>::Ptr whole_scene_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*latest_cloud_, *whole_scene_cloud);

        cv_bridge::CvImagePtr cv_image_bridge = cv_bridge::toCvCopy(msg->mask, "mono8");
        cv::Mat binary_mask_image = cv_image_bridge->image;

        // extract masked points from point cloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr scene_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        for (int row_y = 0; row_y < binary_mask_image.rows; ++row_y) {
            for (int col_x = 0; col_x < binary_mask_image.cols; ++col_x) {
                if (binary_mask_image.at<uint8_t>(row_y, col_x) > 0) {
                    int cloud_index = row_y * binary_mask_image.cols + col_x;
                    if (cloud_index < (int)whole_scene_cloud->points.size()) {
                        pcl::PointXYZ p = whole_scene_cloud->points[cloud_index];
                        if (pcl::isFinite(p)) {
                            scene_cloud->points.push_back(p);
                        }
                    }
                }
            }
        }

        if (scene_cloud->points.size() < 10) {
            RCLCPP_WARN(this->get_logger(), "Not enough points for %s (only %zu points)", 
                       object_name.c_str(), scene_cloud->points.size());
            return;
        }

        perform_icp(scene_cloud, object_name, msg->orientation_angle, latest_cloud_->header);
    }

    std::string normalize_label(const std::string& input)
    {
        std::string result = input;
        std::transform(result.begin(), result.end(), result.begin(), ::tolower);
        result.erase(std::remove(result.begin(), result.end(), ' '), result.end());
        result.erase(std::remove(result.begin(), result.end(), '-'), result.end());
        result.erase(std::remove(result.begin(), result.end(), '_'), result.end());
        return result;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr load_mesh_template(const std::string& object_name)
    {
        std::string key = normalize_label(object_name);
        
        if (mesh_cache_.find(key) != mesh_cache_.end()) {
            return mesh_cache_[key];
        }

        // map object names to 2D mesh files for icp (objects viewed from top)
        std::string filename;
        
        // extract first object from compound descriptions
        size_t above_pos = key.find("above");
        size_t below_pos = key.find("below");
        size_t near_pos = key.find("near");
        
        std::string primary_object = key;
        if (above_pos != std::string::npos) {
            primary_object = key.substr(0, above_pos);
        } else if (below_pos != std::string::npos) {
            primary_object = key.substr(0, below_pos);
        } else if (near_pos != std::string::npos) {
            primary_object = key.substr(0, near_pos);
        }
        
        // now match based on primary object
        if (primary_object.find("heart") != std::string::npos) {
            filename = "heart2d.stl";
        } else if (primary_object.find("star") != std::string::npos) {
            filename = "star2d.stl";
        } else if (primary_object.find("cube") != std::string::npos) {
            filename = "cube2d.stl";
        } else if (primary_object.find("cylinder") != std::string::npos || primary_object.find("circle") != std::string::npos) {
            filename = "cylinder2d.stl";
        } else if (primary_object.find("box") != std::string::npos) {
            filename = "cube2d.stl";
        } else {
            filename = "cube2d.stl";
        }

        std::string full_path = mesh_path_;
        if (!full_path.empty() && full_path.back() != '/') {
            full_path += "/";
        }
        full_path += filename;
        
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PolygonMesh mesh;
        
        // load STL
        if (pcl::io::loadPolygonFileSTL(full_path, mesh) == -1) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load: %s", full_path.c_str());
            return nullptr;
        }

        pcl::fromPCLPointCloud2(mesh.cloud, *cloud);
        
        if (cloud->points.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Loaded mesh is empty: %s", full_path.c_str());
            return nullptr;
        }

        // scale mesch
        double unit_scale = mesh_in_mm_ ? 0.001 : 1.0;
        
        for (auto& p : cloud->points) {
            p.x = p.x * unit_scale * mesh_scale_;
            p.y = p.y * unit_scale * mesh_scale_;
            p.z = p.z * unit_scale * mesh_scale_;
        }

        mesh_cache_[key] = cloud;
        RCLCPP_INFO(this->get_logger(), "Loaded mesh: %s (%zu points, scale: %.4f)", 
                    filename.c_str(), cloud->points.size(), mesh_scale_);
        return cloud;
    }

    void perform_icp(pcl::PointCloud<pcl::PointXYZ>::Ptr scene_cloud, 
                     const std::string& object_name,
                     double orientation_angle,
                     std_msgs::msg::Header header)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr model = load_mesh_template(object_name);
        if (!model) return;

        RCLCPP_INFO(this->get_logger(), "ICP: Model=%zu pts, Scene=%zu pts, Angle=%.2f° for '%s'",
                    model->points.size(), scene_cloud->points.size(), 
                    orientation_angle * 180.0 / M_PI, object_name.c_str());

        // compute scene centroid for initial position guess
        Eigen::Vector4f scene_centroid;
        pcl::compute3DCentroid(*scene_cloud, scene_centroid);

        // create the initial guess: sam rotation plus scene centroid position
        Eigen::Matrix4f initial_guess = Eigen::Matrix4f::Identity();
        initial_guess(0,0) = std::cos(orientation_angle);
        initial_guess(0,1) = -std::sin(orientation_angle);
        initial_guess(1,0) = std::sin(orientation_angle);
        initial_guess(1,1) = std::cos(orientation_angle);
        initial_guess(0,3) = scene_centroid[0];
        initial_guess(1,3) = scene_centroid[1];
        initial_guess(2,3) = scene_centroid[2];

        // run the icp
        pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        icp.setInputSource(model);
        icp.setInputTarget(scene_cloud);
        
        // tuned for small objecsts
        icp.setMaxCorrespondenceDistance(0.02);
        icp.setMaximumIterations(100);
        icp.setTransformationEpsilon(1e-9);
        icp.setEuclideanFitnessEpsilon(1e-6);

        pcl::PointCloud<pcl::PointXYZ> aligned;
        icp.align(aligned, initial_guess);

        if (!icp.hasConverged()) {
            RCLCPP_WARN(this->get_logger(), "ICP failed for %s", object_name.c_str());
            return;
        }

        Eigen::Matrix4f final_transform = icp.getFinalTransformation();
        
        double fitness_score = icp.getFitnessScore();
        double match_quality = std::max(0.0, 100.0 * (1.0 - std::min(fitness_score / 0.001, 1.0)));
        
        RCLCPP_INFO(this->get_logger(), 
                    "ICP SUCCESS: '%s' | Fitness: %.6f | Match: %.1f%%",
                    object_name.c_str(), fitness_score, match_quality);

        // publish the poses
        publish_pose(final_transform, object_name, header);
        
        // create visualisation marker
        create_marker(final_transform, object_name, header);
        
        // publish all markers
        publish_all_markers(header);
    }

    void publish_pose(const Eigen::Matrix4f& transform, const std::string& object_name, std_msgs::msg::Header header)
    {
        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header = header;
        
        // also encode the object names
        std::string key = normalize_label(object_name);
        std::string object_type;
        if (key.find("heart") != std::string::npos) {
            object_type = "heart";
        } else if (key.find("star") != std::string::npos) {
            object_type = "star";
        } else if (key.find("cube") != std::string::npos) {
            object_type = "cube";
        } else if (key.find("cylinder") != std::string::npos || key.find("circle") != std::string::npos) {
            object_type = "cylinder";
        } else {
            object_type = "unknown";
        }
        pose_msg.header.frame_id = fixed_frame_ + "/" + object_type;
        
        // Apply rotation correction if needed (heart)
        Eigen::Matrix4f corrected_transform = transform;
        
        if (key.find("heart") != std::string::npos) {
            double correction_angle = 120.0 * M_PI / 180.0;
            //double correction_angle = 0;

            Eigen::Matrix4f z_rotation = Eigen::Matrix4f::Identity();
            z_rotation(0,0) = std::cos(correction_angle);
            z_rotation(0,1) = -std::sin(correction_angle);
            z_rotation(1,0) = std::sin(correction_angle);
            z_rotation(1,1) = std::cos(correction_angle);
            corrected_transform = corrected_transform * z_rotation;
        }
        
        // extract pose from transform
        pose_msg.pose.position.x = corrected_transform(0, 3);
        pose_msg.pose.position.y = corrected_transform(1, 3);
        pose_msg.pose.position.z = corrected_transform(2, 3) + 0.03;  // Offset for 3D mesh
        
        Eigen::Quaternionf q(corrected_transform.block<3,3>(0,0));
        pose_msg.pose.orientation.x = q.x();
        pose_msg.pose.orientation.y = q.y();
        pose_msg.pose.orientation.z = q.z();
        pose_msg.pose.orientation.w = q.w();
        
        publisher_poses_->publish(pose_msg);
    }

    void create_marker(const Eigen::Matrix4f& transform, const std::string& object_name, std_msgs::msg::Header header)
    {
        std::string key = normalize_label(object_name);

        visualization_msgs::msg::Marker marker;
        marker.header = header;
        marker.header.frame_id = fixed_frame_;
        marker.ns = "icp_objects";
        marker.id = std::hash<std::string>{}(object_name);
        marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // apply the rotation correction to transform BEFORE extracting position
        Eigen::Matrix4f corrected_transform = transform;
        
        // manual correction for heart shape
        if (key.find("heart") != std::string::npos) {
            double correction_angle = 120.0 * M_PI / 180.0;
            Eigen::Matrix4f z_rotation = Eigen::Matrix4f::Identity();
            z_rotation(0,0) = std::cos(correction_angle);
            z_rotation(0,1) = -std::sin(correction_angle);
            z_rotation(1,0) = std::sin(correction_angle);
            z_rotation(1,1) = std::cos(correction_angle);
            corrected_transform = corrected_transform * z_rotation;
        }

        //camera paralaxis
        marker.pose.position.x = corrected_transform(0, 3);
        marker.pose.position.y = corrected_transform(1, 3);
        marker.pose.position.z = corrected_transform(2, 3) + 0.03;
        
        Eigen::Quaternionf q(corrected_transform.block<3,3>(0,0));
        marker.pose.orientation.x = q.x();
        marker.pose.orientation.y = q.y();
        marker.pose.orientation.z = q.z();
        marker.pose.orientation.w = q.w();

        // extract primary object
        size_t above_pos = key.find("above");
        size_t below_pos = key.find("below");
        size_t near_pos = key.find("near");
        
        std::string primary_object = key;
        if (above_pos != std::string::npos) {
            primary_object = key.substr(0, above_pos);
        } else if (below_pos != std::string::npos) {
            primary_object = key.substr(0, below_pos);
        } else if (near_pos != std::string::npos) {
            primary_object = key.substr(0, near_pos);
        }

        // meshes
        if (primary_object.find("heart") != std::string::npos) {
            marker.mesh_resource = "package://robot40_description/meshes/heart.stl";
        } else if (primary_object.find("star") != std::string::npos) {
            marker.mesh_resource = "package://robot40_description/meshes/star.stl";
        } else if (primary_object.find("cube") != std::string::npos) {
            marker.mesh_resource = "package://robot40_description/meshes/cube.stl";
        } else if (primary_object.find("cylinder") != std::string::npos || primary_object.find("circle") != std::string::npos) {
            marker.mesh_resource = "package://robot40_description/meshes/cylinder.stl";
        } else if (primary_object.find("box") != std::string::npos) {
            marker.mesh_resource = "package://robot40_description/meshes/cube.stl";
        } else {
            marker.mesh_resource = "package://robot40_description/meshes/cube.stl";
        }

        // mesh scale
        marker.scale.x = marker.scale.y = marker.scale.z = marker_scale_;
        
        marker.color.a = 0.8;
        
        // colours
        if (key.find("green") != std::string::npos) {
            marker.color.g = 1.0;
            marker.color.r = 0.0;
            marker.color.b = 0.0;
        } else if (key.find("blue") != std::string::npos) {
            marker.color.b = 1.0;
            marker.color.r = 0.0;
            marker.color.g = 0.0;
        } else if (key.find("red") != std::string::npos) {
            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;
        } else if (key.find("yellow") != std::string::npos) {
            marker.color.r = marker.color.g = 1.0;
            marker.color.b = 0.0;
        } else {
            marker.color.r = marker.color.g = marker.color.b = 0.5;
        }

        active_markers_[object_name] = marker;
    }

    void publish_all_markers(std_msgs::msg::Header header)
    {
        visualization_msgs::msg::MarkerArray marker_array;
        
        // add all active markers
        for (const auto& pair : active_markers_) {
            marker_array.markers.push_back(pair.second);
        }
        
        // delete markers that ought be removed
        for (int i = marker_array.markers.size(); i < 10; ++i) {
            visualization_msgs::msg::Marker delete_marker;
            delete_marker.header = header;
            delete_marker.header.frame_id = fixed_frame_;
            delete_marker.ns = "icp_objects";
            delete_marker.id = i;
            delete_marker.action = visualization_msgs::msg::Marker::DELETE;
            marker_array.markers.push_back(delete_marker);
        }
        
        publisher_marker_array_->publish(marker_array);
        RCLCPP_INFO(this->get_logger(), "Published %zu markers to RViz", active_markers_.size());
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ICPNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}