#ifndef TCPSOCKET_CLIENT_H
#define TCPSOCKET_CLIENT_H

#include <iostream>
#include <functional>
#include <string>
#include <unordered_map>
#include <nlohmann/json.hpp>
#include "hv/TcpClient.h"
#include "yaml-cpp/yaml.h"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <thread>
#include <mutex>
#include "file_update.h"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float32.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "std_msgs/msg/bool.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include "std_msgs/msg/int8.hpp"
#include "file_download.h"
#include "file_update.h"
#include "map_server.h"
#include "common.h"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "device_identifier.h"
#include "keyframe_msgs/srv/locate.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include "nav2_msgs/srv/locate.hpp"
#include "unitree_api/msg/request.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "unitree_go/msg/wireless_controller.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "fault_manager.h"
#include "sensor_msgs/msg/image.hpp"
#include <rclcpp/clock.hpp>
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
namespace fs = std::filesystem;
//考虑两种用户情况:
//1.用户没有地图 先建图开始 建图结束 下发定位点 开始导航
//2.用户有地图 下发定位点 开始导航
//底盘节点 自启动
// 建图开始: 建图节点启动 导航节点杀死
// 建图结束: 建图节点关闭
// 下发路径规划点
// 开始导航: 导航节点开启
// 导航结束: 什么都不动
// ----------------------------------
// 选择地图
// 下发路径规划点
// 开始导航:启动导航节点
// 导航结束:什么都不动


using json = nlohmann::json;
using namespace hv;
using Nav2_client = nav2_msgs::action::NavigateToPose;
using ClientGoalHandle = rclcpp_action::ClientGoalHandle<Nav2_client>;
class TcpSocketClientSingleton 
{
public:
    using MsgHandler = std::function<void(const std::string&)>;
    static TcpSocketClientSingleton& getInstance() 
    {
        static TcpSocketClientSingleton instance;
        return instance;
    }

    void sendConnect() 
    {
        json j = {{"path", "connect"}, {"cid", get_sn()}, {"intvl", 60}};
        send(j.dump());
    }

    void start_nv(){
        std::cout << "start navigation node" << std::endl;
        node_start(PKG_TYPE_NAVIGATION);
    }
    //初始化函数
    void init() 
    {

        loadConfigFromYAML(PKG_YAML_PATH, pkg_configs);

        cameraConfig = loadConfig(config_yaml_path);

        tcpConfig = loadTcpConfig(tcp_yaml_path);

        std::cout << "front: " << cameraConfig.qzsxt << std::endl;
        std::cout << "rear: " << cameraConfig.hzsxt << std::endl;

        std::cout << "tcp ip: " << tcpConfig.ip << std::endl;
        std::cout << "tcp port: " << tcpConfig.port << std::endl;

        // printPkgConfig();

        initMessageHandlers();

        client_.onConnection = [this](const SocketChannelPtr& conn) {
            std::string peeraddr = conn->peeraddr();
            if (conn->isConnected()) {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Connected successfully %s connfd=%d", peeraddr.c_str(), conn->fd());
                sendConnect();
            } else {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "disconnected to %s connfd=%d", peeraddr.c_str(), conn->fd());
            }
        };

        client_.onMessage = [&](const SocketChannelPtr& conn, Buffer* buf) {
            std::string msg((char*)buf->data(), (int)buf->size());
            try {
                json j = json::parse(msg);
                std::string cmd = j["path"];
                clear_heart_cnt();
                auto it = msgHandlers.find(cmd);
                if (it != msgHandlers.end()) {
                    it->second(msg);
                } else {
                    RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Unknown message type: %s", cmd.c_str());
                }
            } catch (const std::exception& e) {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Failed to parse message: %s", e.what());
            }
        };
        
        client_.onWriteComplete = [](const SocketChannelPtr& channel, Buffer* buf) {
            // RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "> %d %s", (int)buf->size(), (char*)buf->data());
        };
        
        reconn_setting_t reconn;
        reconn_setting_init(&reconn);
        reconn.min_delay = 1000;
        reconn.max_delay = 10000;
        reconn.delay_policy = 2;
        client_.setReconnect(&reconn);
        start_time_ = std::chrono::steady_clock::now();
        //导航默认启动使用默认的地图
        //startNav();
    }

    void start() {
        tcpConfig = loadTcpConfig(tcp_yaml_path);

        if((!tcpConfig.ip.empty()) && (tcpConfig.port != 0)){
            // int connfd = client_.createsocket(tcpConfig.ip, std::to_string(tcpConfig.port).c_str());
            int connfd = client_.createsocket(tcpConfig.port, tcpConfig.ip.c_str());
            if (connfd < 0) {
                return;
            }
            reconn_setting_t reconn;
            reconn_setting_init(&reconn);
            reconn.min_delay = 1000;
            reconn.max_delay = 10000;
            reconn.delay_policy = 2;
            client_.setReconnect(&reconn);
            client_.start();
        }
    }

    void stop() 
    {
        client_.setReconnect(NULL);
        client_.closesocket();
    }


    void send(const std::string& msg) 
    {
        if (client_.isConnected()) {
            client_.send(msg);
        } else {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "[TcpSocketClient] Cannot send: Not connected!");
        }
    }

    std::string get_sn(void){
        // return sn_;
        return DeviceIdentifier::getInstance().getUniqueID();
    }

    void set_sn(std::string sn){
        sn_ = sn;
    }

    std::string get_area_id(void){
        return area_id_;
    }

    void set_area_id(std::string area_id){
        area_id_ = area_id;
    }

    std::string get_plan_id(void){
        return plan_id_;
    }

    void set_plan_id(std::string plan_id){
        plan_id_ = plan_id;
    }

    std::string get_task_id(void){
        return task_id_;
    }

    void set_task_id(std::string task_id){
        task_id_ = task_id;
    }

    void set_map_id(std::string map_id){
        map_id_ = map_id;
    }

    std::string get_map_id(void){
        return map_id_;
    }

    //节点状态
    void pcd_mapping_ready_Callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "pcd_mapping_ready_Callback: %d", msg->data);
        try
        {
            slam_status = msg->data; //存储slam状态
            createUploadMappingPointcloudStatus(msg->data);
        }
        catch(const std::exception &e)
        {
            RCLCPP_INFO(node_->get_logger(), "Exception in send: %s", e.what());
        }
        
    }

    void localization_ready_Callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "localization_ready_Callback: %d", msg->data);
        createLocationNodeStatus(true);
    }

    void topogrid_ready_Callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "topogrid_ready_Callback: %d", msg->data);
        createUploadMappingGridmapStatus(true);
    }

    void navigation_ready_Callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        if(ready_status == "ready")
            return;
        RCLCPP_INFO(node_->get_logger(), "navigation_ready_Callback: %d", msg->data);
        navigation_status = msg->data;
        nav_Status = "none";
        createNavigationNodeStatus(true);
        ready_status = "ready";
    }

    void set_node(rclcpp::Node::SharedPtr n) 
    {
        node_ = n;
        auto global_costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap",node_,"map");
        auto local_costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap",node_,"odom");
        global_costmap_ros->on_configure(node_->get_clock()->now());
        global_costmap_ros->on_activate(node_->get_clock()->now());
        global_costmap_ = global_costmap_ros->getCostmap();
        local_costmap_ros->on_configure(node_->get_clock()->now());
        local_costmap_ros->on_activate(node_->get_clock()->now());
        local_costmap_ = local_costmap_ros->getCostmap();
        //创建遥控器
        wireless_controller_pub_ = node_->create_publisher<unitree_go::msg::WirelessController>("/wirelesscontroller", 10);
        //创建接口api
        api_pub = node_->create_publisher<unitree_api::msg::Request>("/api/sport/request",10);
        //创建客户端 负责重定位
        //nav2_msgs::srv::Locate

        local_client = node_->create_client<nav2_msgs::srv::Locate>("sc_initial_pose");
        // 发布重定位话题
        goal_loc_pub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/web_loc_goal_pose", 10);
        //发布导航目标点话题
        goal_pub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        //订阅 雷达话题
        pointcloud_sub = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/c16/lslidar_point_cloud",
            10,
            std::bind(&TcpSocketClientSingleton::pointCloudCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );
        //创建地图的订阅者
        map_subscriber_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>("/map",10,
        std::bind(&TcpSocketClientSingleton::mapCallback,&TcpSocketClientSingleton::getInstance(),std::placeholders::_1));
        //发布速度话题
        manual_cmd_vel_pub = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_key", 10);
        //发布切换模式话题
        mode_pub = node_->create_publisher<std_msgs::msg::Int32>("/conversion", 10);
        //设置最大的速度
        max_speed_pub = node_->create_publisher<std_msgs::msg::Float32>("/set_max_speed", 10);
        //订阅里程计话题
        //geometry_msgs/msg/PoseWithCovarianceStamped
        odom_sub = node_->create_subscription<nav_msgs::msg::Odometry>(
            "/odom",
            1000,
            std::bind(&TcpSocketClientSingleton::odomCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );
        amcl_pose_sub = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/amcl_pose",
            10,
            std::bind(&TcpSocketClientSingleton::amclPoseCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );
        //重定位是否成功的话题
        sub_relocal_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/Relocal_flag", 10,
            std::bind(&TcpSocketClientSingleton::RelocalCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1));
        //实例化 导航客户端

        goal_client_ = rclcpp_action::create_client<Nav2_client>(
            node_,
            "navigate_to_pose");
        goal_options_ = rclcpp_action::Client<Nav2_client>::SendGoalOptions();
        //初始成功完成之后设定好对应的回调函数
        //导航目标点成功响应回调
        goal_options_.goal_response_callback = std::bind(&TcpSocketClientSingleton::goal_response_callback,this,std::placeholders::_1);
        //导航目标点反馈回调
        goal_options_.feedback_callback = std::bind(&TcpSocketClientSingleton::feedback_callback,this,std::placeholders::_1,std::placeholders::_2);
        //结果回调
        goal_options_.result_callback = std::bind(&TcpSocketClientSingleton::result_callback,this,std::placeholders::_1);
        //定位是否成功的话题 这个导航节点来发布这个定位是否定时的信息
        sub_local_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/Local_flag", 10,
            std::bind(&TcpSocketClientSingleton::LocalCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1));
        
        
        //是否融合RTK定位
        sub_gps_add = node_->create_subscription<std_msgs::msg::Bool>(
            "/GPS_add_flag", 10,
            std::bind(&TcpSocketClientSingleton::GpsAddCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1));
        //到达目标点
        sub_arrive_goal = node_->create_subscription<std_msgs::msg::Int8>(
            "/stop", 1,
            std::bind(&TcpSocketClientSingleton::ArriveCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1));
            
        //节点启动状态 建图节点
        sub_pcd_mapping_node_ready_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/mapping_node_ready",
            10,
            std::bind(&TcpSocketClientSingleton::pcd_mapping_ready_Callback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );
        //定位节点启动状态 定位节点
        sub_localization_node_ready_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/localization_node_ready",
            10,
            std::bind(&TcpSocketClientSingleton::localization_ready_Callback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );
        //地图网格图启动状态 地图服务启动节点
        sub_topogrid_node_ready_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/topogrid_node_ready",
            10,
            std::bind(&TcpSocketClientSingleton::topogrid_ready_Callback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );
        //导航节点启动状态 导航节点启动
        sub_navigation_node_ready_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/navigation_node_ready",
            10,
            std::bind(&TcpSocketClientSingleton::navigation_ready_Callback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );

        //全局规划路径
        path_sub = node_->create_subscription<nav_msgs::msg::Path>(
            "/plan",
            10,
            std::bind(&TcpSocketClientSingleton::pathCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1));

        //所有导航任务完成,导航的所有任务完成,导航节点会发布这个话题
        task_completed_sub = node_->create_subscription<std_msgs::msg::Bool>(
            "/task_completed", 10, std::bind(&TcpSocketClientSingleton::task_completed_callback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1));   
        //模式切换成功订阅者 /switch_flag
        switch_sub_ = node_->create_subscription<std_msgs::msg::String>("/mode",10,std::bind(&TcpSocketClientSingleton::mode_callback,this,std::placeholders::_1));
        //负责上报故障信息的定时器
        timer_ = node_->create_wall_timer(std::chrono::milliseconds(500),std::bind(&TcpSocketClientSingleton::evaluate,this));
        //负责检查各个传感器状态的定时器
        error_check_timer_ = node_->create_wall_timer(std::chrono::milliseconds(200),std::bind(&TcpSocketClientSingleton::error_check,this));
        //订阅相机话题
        camera_subscriber_ = node_->create_subscription<sensor_msgs::msg::Image>(
            "/unitree_camera/front/image_raw",
            10,
            std::bind(&TcpSocketClientSingleton::cameraCallback, &TcpSocketClientSingleton::getInstance(), std::placeholders::_1)
        );
        gps_subscriber_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
            "gps/fix",
            10,
            std::bind(&TcpSocketClientSingleton::GpsCallback,this,std::placeholders::_1)
        );
        imu_subscriber_ = node_->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data",                         
            10,                                   
            std::bind(&TcpSocketClientSingleton::ImuCallback, this, std::placeholders::_1));
        //电池状态订阅
        battery_subscriber_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
            "battery_state",                    // 电池状态话题名
            10,                                 // 队列大小
            std::bind(&TcpSocketClientSingleton::BatteryCallback, this, std::placeholders::_1)
        );
        //坐下
        api_map["STANDDOWN"] = 1005;
        api_map["BALANCESTAND"] = 1002;
        navigation_status = false;
    }

    rclcpp::Node::SharedPtr get_node() const {
        return node_;
    }

//#pragma region  //建图

    //设备端建图完成地图上传
    // void createUploadMaps(
    //     const std::string& url_pcd,
    //     const std::string& url_txt,
    //     const std::string& url_pgm,
    //     const std::string& url_yaml,
    //     const std::string& url_path
    // ) {
    //     json msg;
    //     msg["path"] = "upload_maps";
    //     msg["code"] = "00";
    //     json data;
    //     data["pcdUrl"] = url_pcd;
    //     data["txtUrl"] = url_txt;
    //     data["pgmUrl"] = url_pgm;
    //     data["yamlUrl"] = url_yaml;
    //     if(!url_path.empty()){
    //         msg["pathUrl"] = url_path;
    //     }
    //     data["cid"] = get_sn();
    //     data["mapId"] = get_map_id();
    //     // data["area_id"] = get_area_id();
    //     msg["data"] = data;
    //     send(msg.dump());
    // }

       void createUploadMaps(
        const std::string& url_pgm,
        const std::string& url_yaml,
        const std::string& url_pcd
    ) {
        json msg;
        msg["path"] = "upload_maps";
        msg["code"] = "00";
        json data;
        data["pgmUrl"] = url_pgm;
        data["yamlUrl"] = url_yaml;
        data["pcdUrl"] = url_pcd;
        data["cid"] = get_sn();
        data["mapId"] = get_map_id();
        msg["data"] = data;
        send(msg.dump());
    }

    //设备上报构图程序启动状态
    void createUploadMappingPointcloudStatus(
        bool status
    ) {
        json msg;
        msg["path"] = "upload_mapping_status";
        msg["code"] = "00";
        json data;
        data["status"] = status;
        data["cid"] = get_sn();
        msg["data"] = data;
        send(msg.dump());
    }

    //设备上报栅格构图启动状态
    void createUploadMappingGridmapStatus(
        bool status
    ) {
        json msg;
        msg["path"] = "upload_mapping_gridmap_status";
        json data;
        data["status"] = status;
        data["cid"] = get_sn();
        // data["area_id"] = get_area_id();
        msg["data"] = data;
        send(msg.dump());
    }

//#pragma endregion

//#pragma region  //定位
    //重定位状态上报
    void createRelocalizeStatus(
        bool status
    ) {
        json msg;
        msg["path"] = "relocalize_status";
        msg["code"] = "00";
        json data;
        data["status"] = status;
        data["mapId"] = get_map_id();
        data["cid"] = get_sn();
        msg["data"] = data;
        send(msg.dump());
    }

    //定位状态上行报文
    void createLocalizeStatus(
        bool status
    ) {
        json msg;
        msg["path"] = "localize_status";
        msg["code"] = "00";
        json data;
        data["status"] = status;
        data["mapId"] = get_map_id();
        data["cid"] = get_sn();
        msg["data"] = data;
        send(msg.dump());
    }

    //是否融合RTK
    void createRTKFusionStatus(
        bool status
    ) {
        json msg;
        msg["path"] = "rtk_fusion_status";
        msg["code"] = "00";
        json data;
        data["status"] = status;
        data["mapId"] = get_map_id();
        data["cid"] = get_sn();
        msg["data"] = data;
        send(msg.dump());
    }

//#pragma endregion

//#pragma region //导航
    //到达目标点上报
    void createUploadGoalReached(void) {
        json msg;
        msg["path"] = "goal_reached";
        msg["code"] = "00";
        json data;
        data["mapId"] = get_map_id();
        data["planId"] = get_plan_id();
        data["taskId"] = get_task_id();
        data["cid"] = get_sn();
        msg["data"] = data;
        send(msg.dump());
    }

    //路径上报
    nav_msgs::msg::Path simplifyPath(const std::vector<geometry_msgs::msg::PoseStamped> &original_path, int max_points) {
        nav_msgs::msg::Path simplified_path;
        int total_points = static_cast<int>(original_path.size());

        if (total_points <= max_points || max_points <= 0) {
            simplified_path.poses = original_path;
            return simplified_path;
        }

        int step = total_points / max_points;
        for (int i = 0; i < total_points; i += step) {
            simplified_path.poses.push_back(original_path[i]);
        }

        // Ensure the last point is always included
        if (simplified_path.poses.empty() || simplified_path.poses.back().pose != original_path.back().pose) {
            simplified_path.poses.push_back(original_path.back());
        }

        return simplified_path;
    }

    void createUploadPath(const nav_msgs::msg::Path &path_msg) {
        json path_json;

        // 可选：你需要在 ROS2 中实现 simplifyPath 函数或略过这步
        const auto &poses = path_msg.poses;
        nav_msgs::msg::Path simplified_path = simplifyPath(poses, 10);
        // const auto &simplified_path = poses; // 简化处理

        path_json["path"] = "upload_path";
        path_json["code"] = "00";
        json data;
        data["mapId"] = get_map_id();
        data["planId"] = get_plan_id();
        data["cid"] = get_sn();
        data["frameId"] = path_msg.header.frame_id;

        data["waypoints"] = json::array();
        for (size_t i = 0; i < simplified_path.poses.size(); ++i) {
            const auto &pose = simplified_path.poses[i];
            json waypoint;
            waypoint["seq"] = static_cast<int>(i);
            nlohmann::json pos_json;
            pos_json["x"] = pose.pose.position.x;
            pos_json["y"] = pose.pose.position.y;
            pos_json["z"] = pose.pose.position.z;
            waypoint["position"] = pos_json;

            nlohmann::json ori_json;
            ori_json["x"] = pose.pose.orientation.x;
            ori_json["y"] = pose.pose.orientation.y;
            ori_json["z"] = pose.pose.orientation.z;
            ori_json["w"] = pose.pose.orientation.w;
            waypoint["orientation"] = ori_json;
            
            data["waypoints"].push_back(waypoint);
        }
        path_json["data"] = data;

        send(path_json.dump());
    }

    //设备上报定位节点启动状态
    void createLocationNodeStatus(
        bool status
    ) {
        json msg;
        msg["path"] = "upload_location_node_status";
        json data;
        data["status"] = status;
        data["map_id"] = get_map_id();
        data["cid"] = get_sn();
        // data["area_id"] = get_area_id();
        msg["data"] = data;
        send(msg.dump());
    }

    //设备上报导航节点启动状态
    void createNavigationNodeStatus(
        bool status
    ) {
        json msg;
        msg["path"] = "upload_navigation_status";
        msg["code"] = "00";
        json data;
        data["status"] = status;
        data["mapId"] = get_map_id();
        data["cid"] = get_sn();
        msg["data"] = data;
        send(msg.dump());
        std::cout<<msg.dump(4)<<std::endl;
    }

//#pragma endregion

//#pragma region //机器人实时位置和里程信息上报 每隔几秒钟上报一次
    void createRobotStatus(double cur_travel_distance, double total_travel_distance) {
        json j;

        j["path"] = "robot_status";
        json data;
        data["cid"] = get_sn();
        data["mapId"] = get_map_id();
        data["curTravelDistance"] = cur_travel_distance;
        data["totalTravelDistance"] = total_travel_distance;
        data["fdjzt"] = 0;
        data["linearVelocity"] = {
            {"x", odom_msg.twist.twist.linear.x},
            {"y", odom_msg.twist.twist.linear.y},
            {"z", odom_msg.twist.twist.linear.z}
        };

        data["angularVelocity"] = {
            {"x", odom_msg.twist.twist.angular.x},
            {"y", odom_msg.twist.twist.angular.y},
            {"z", odom_msg.twist.twist.angular.z}
        };

        data["position"] = {
            {"x", odom_msg.pose.pose.position.x},
            {"y", odom_msg.pose.pose.position.y},
            {"z", odom_msg.pose.pose.position.z}
        };
        j["faultArray"] = json::array();
        for(RobotFault &e:fault_manager_.getActiveFaults())
        {
            json item;
            item["faultId"]    = e.faultId;
            item["faultCode"]  = e.faultCode;
            item["faultLevel"] = e.level;
            item["faultName"]  = e.faultName;
            item["belongModule"] = ModuleToString(e.module);
            item["relatedStatusField"] = RelatedStatusFieldToString(e.relatedField);
            j["faultArray"].push_back(item);
        }
        json orientation;
        orientation["roll"] = roll_;
        orientation["pitch"] = pitch_;
        orientation["yaw"] = yaw_;
        data["orientation"] = orientation;
        data["mode"] = mode_;
        data["slamStatus"] = slam_status;
        data["navStatus"] = nav_Status;
        // std::cout<<nav_Status<<std::endl;
        data["planId"] = get_plan_id();
        j["data"] = data;
        //设置缩进空格数
        std::cout<<"robot_status"<<j.dump(4)<<std::endl;
        send(j.dump());
    }

//#pragma endregion
    //设置的是等待十秒超时
    void navTimeoutCallback()
    {
        if(nav_timeoutTime > 0)
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME),"当前剩余时间为%d",nav_timeoutTime);
            nav_timeoutTime--;
            if(nav_timeoutTime <= 0)
            {
                if (task_running_) 
                {
                    RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "navTimeoutCallback, processNextTarget %zu", current_index_ + 1);
                    // 停止当前任务，处理下一个目标点
                    task_running_ = false;
                    current_index_++;
                    processNextTarget();
                }
            }
        }
    }

    int add_get_heart_cnt(){
        heart_cnt++;
        return heart_cnt;
    }

    void clear_heart_cnt(){
        heart_cnt = 0;
    }
    //重定位请求
    void sendRelocationRequest(const geometry_msgs::msg::PoseWithCovarianceStamped& pose) 
    {   
        //等待服务端启动
        if (!local_client->wait_for_service(std::chrono::seconds(1))) 
        {
            RCLCPP_WARN(node_->get_logger(), "Service not available, waiting...");
        }
        //创建请求
        auto request = std::make_shared<nav2_msgs::srv::Locate::Request>();
        request->pose = pose;
        //异步发送请求并等待响应
        auto future = local_client->async_send_request(request);
        // 处理响应
        try 
        {
            auto response = future.get();
            if (response->success) 
            {
                RCLCPP_INFO(node_->get_logger(), "Relocation successful: %s", response->message.c_str());
                // 发送成功的报文
                json success_msg;
                success_msg["path"] = "relocalize_status";
                success_msg["status"] = "success";
                json data;
                data["map_id"] = get_map_id();
                data["cid"] = get_sn();
                success_msg["data"] = data;
                std::cout<<success_msg.dump(4)<<std::endl;
                send(success_msg.dump());
            } 
            else 
            {
                //这里上传重定位失败
                fault_manager_.raiseFault("F013");
                RCLCPP_ERROR(node_->get_logger(), "Relocation failed with error code %d: %s", response->error_code, response->message.c_str());
                // 发送失败的报文
                json failure_msg;
                //relocalize_status
                failure_msg["path"] = "relocalize_status";
                failure_msg["status"] = "failure";
                json data;
                data["map_id"] = get_map_id();
                data["cid"] = get_sn();
                failure_msg["data"] = data;
                std::cout<<failure_msg.dump(4)<<std::endl;
                send(failure_msg.dump());
            }
        } 
        catch (const std::exception& e) 
        {
            RCLCPP_ERROR(node_->get_logger(), "Service call failed: %s", e.what());
        }
    }
    
    /**************************************************************************
    函数功能：动作反馈信息处理回调函数
    返回  值：无
    **************************************************************************/
    void feedback_callback(
        rclcpp_action::ClientGoalHandle<Nav2_client>::SharedPtr goal_handle,
        const std::shared_ptr<const Nav2_client::Feedback> feedback_msg)
    {
        RCLCPP_INFO(node_->get_logger(), "Feedback callback triggered!");
        // 检查反馈消息是否有效
        if (feedback_msg) 
        {
            RCLCPP_INFO(node_->get_logger(), 
                "Received feedback: distance remaining = %.2f m",
                feedback_msg->distance_remaining);
        }
    }

    void goal_response_callback(const std::shared_ptr<ClientGoalHandle> goal_handle)
    {
        
        if (!goal_handle) 
        {
            RCLCPP_ERROR(node_->get_logger(), "Goal was rejected by server");
        } 
        else 
        {
            // current_goal_handle_ = goal_handle;
            //goal_handle_future_ = goal_handle;
            RCLCPP_INFO(node_->get_logger(), "Goal accepted by server, waiting for result");
        }
    }
    /**************************************************************************
    函数功能：动作结果回调函数
    返回  值：无
    **************************************************************************/
   void result_callback(const ClientGoalHandle::WrappedResult& result)
    {
        json j;
        json data;
        switch(result.code)
        {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(node_->get_logger(), "Goal was succeeded!");
                j["path"] = "goal_reached";
                std::cout << "arrive ok" << std::endl;
                data["status"] = true;
                data["map_id"] = get_map_id(); 
                data["cid"] = get_sn(); 
                // data["area_id"] = get_area_id(); 
                j["data"] = data;
                std::cout << j.dump(4) << std::endl;
                send(j.dump());
                plan_flag = false;//重新开启规划路径
                onTaskCompleted();
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(node_->get_logger(), "Goal was aborted");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(node_->get_logger(), "Goal was canceled");
                break;
            default:
                RCLCPP_ERROR(node_->get_logger(), "Unknown result code");
                break;
        }
    }
    void publishWirelessController() 
    {
        auto msg = unitree_go::msg::WirelessController();
        msg.lx = 0.0;
        msg.ly = 0.0;
        msg.rx = 0.0;
        msg.ry = 0.0;
        for(auto &e :wire_command)
        {
            msg.keys = e;
            wireless_controller_pub_->publish(msg);
            RCLCPP_INFO(node_->get_logger(), "Published WirelessController with keys: %d", msg.keys);
            //沉睡 0.1s
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

     //mapping
    void startMapping() {
        // 注意内部的双引号需要用反斜杠转义
        // 整合后的完整command字符串
        std::string command =  
        "screen -dmS mapping bash -c \"cd /home/unitree/UNITREE_B2_WS && "
        // 第一步：统一加载所有需要的环境变量（先加载完，避免环境变量缺失）
        "source /home/unitree/UNITREE_B2_WS/install/setup.bash && "
        "source ~/ws_livox/install/setup.bash && "
        "source ~/yln_3Dslam/install/setup.bash && "
        // 第二步：两个launch命令后台并行执行（加&），最后用wait等待所有后台进程
        "ros2 launch slam_gmapping slam_gmapping.launch.py & "
        "ros2 launch fast_lio mapping.launch.py & "
        "wait; exec bash\"";
        //  source ~/ws_livox/install/setup.bash && source ~/yln_3Dslam/install/setup.bash &&ros2 launch fast_lio mapping.launch.py
        std::cout << "command " << command << std::endl;
        std::system(command.c_str());  // 执行启动命令
    }

    void stopMapping() {
        // 读取所有rtk会话ID
        FILE* pipe = popen("bash -c 'screen -ls | grep mapping | cut -d \".\" -f 1'", "r");
        if (!pipe) {
            std::cout << "无法获取会话列表" << std::endl;
            return;
        }
        
        char buffer[128];
        std::string session_id;
        // 逐个终止会话
        while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
            session_id = buffer;
            // 去除换行符
            session_id.erase(session_id.find_last_not_of(" \t\n\r") + 1);
            
            if (!session_id.empty()) {
                std::string kill_cmd = "screen -S " + session_id + " -X quit";
                std::cout << "终止会话: " << kill_cmd << std::endl;
                std::system(kill_cmd.c_str());
            }
        }
        pclose(pipe);
    }

     //nav
    void startNav() {
        // 注意内部的双引号需要用反斜杠转义
        std::string command =  "screen -dmS nav bash -c \"cd /home/unitree/UNITREE_B2_WS && source /home/unitree/UNITREE_B2_WS/install/setup.bash && ros2 launch nav2 bringup.launch.py; exec bash\"";
        std::cout << "command " << command << std::endl;
        std::system(command.c_str());  // 执行启动命令
    }

    void stopNav() {
        // 读取所有rtk会话ID
        FILE* pipe = popen("bash -c 'screen -ls | grep nav | cut -d \".\" -f 1'", "r");
        if (!pipe) {
            std::cout << "无法获取会话列表" << std::endl;
            return;
        }
        
        char buffer[128];
        std::string session_id;
        // 逐个终止会话
        while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
            session_id = buffer;
            // 去除换行符
            session_id.erase(session_id.find_last_not_of(" \t\n\r") + 1);
            
            if (!session_id.empty()) {
                std::string kill_cmd = "screen -S " + session_id + " -X quit";
                std::cout << "终止会话: " << kill_cmd << std::endl;
                std::system(kill_cmd.c_str());
            }
        }
        pclose(pipe);
    }
    bool is_node_running(const std::string& node_name) 
    {
        // 构建shell命令: ros2 node list | grep "node_name"
        std::string command = "ros2 node list | grep \"" + node_name + "\" > /dev/null 2>&1";
        // 执行命令并获取返回值
        int result = system(command.c_str());
        // sstem()返回0表示命令执行成功（找到匹配的节点）
        return (result == 0);
    }
private:
    // ... 现有代码 ...
    // rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_sub;
    // geometry_msgs::msg::PoseWithCovarianceStamped amcl_msg;  // 存储最新的 amcl_pose 消息
    // rclcpp::Clock steady_rosclock(rclcpp::ClockType::Steady);
    //协方差的成员变量
    nav2_costmap_2d::Costmap2D* global_costmap_;
    nav2_costmap_2d::Costmap2D* local_costmap_;
    nav_msgs::msg::OccupancyGrid last_map_;
    std::chrono::steady_clock::time_point last_map_time_;
    bool map_received_;
    bool nav_started_ = true;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    geometry_msgs::msg::TransformStamped prev_tf_;
    double cov_x,cov_y,cov_yaw;
    std::chrono::steady_clock::time_point start_time_;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
    std::mutex imu_time_mutex_;
    std::chrono::steady_clock::time_point last_imu_time_;
    int drop_cnt_serve = 0;
    std::mutex gps_time_mutex_;
    std::chrono::steady_clock::time_point last_gps_time_;
    std::chrono::steady_clock::time_point last_image_time_;
    std::mutex image_time_mutex_;
    // bool lidar_received = false;
    int drop_cnt_ = 0;
    bool drop_fault_reported_ = false;
    int DROP_THRESHOLD = 20; //丢包阈值
    int normal_cnt_ = 0;
    const int NORMAL_STABLE_THRESHOLD = 10;
    std::mutex lidar_mutex_;
    std::chrono::steady_clock::time_point last_msg_lidar;
    std::chrono::steady_clock::time_point prev_lidar_stamp;
    FaultManager fault_manager_;
    RobotFault robot_fault_;
    std::shared_future<ClientGoalHandle::SharedPtr> goal_handle_future_;
    Nav2_client::Goal Return_Flight = Nav2_client::Goal(); 
    Nav2_client::Goal Charging_pile = Nav2_client::Goal();
    std::string nav2_node = "nav2_container";
    bool plan_flag = false;
    std::string nav_Status = "none"; //runing 导航中 pause 暂停中
    bool navigation_status;
    std::vector<int> wire_command = {1,1,0,1,1}; //遥控器的命令
    int map_upload_count = 0;  // 新增：地图上传计数器
    const int MAP_UPLOAD_THRESHOLD = 6;  // 新增：地图上传阈值，每10次地图回调上传一次
    bool map_up_load_flag; //地图上传标志位
    //map消息定义
    bool slam_status; //存储slam状态
    //创建一个消息
    unitree_api::msg::Request request;
    //增加一个控制发布者
    std::map<std::string, int> api_map;
    rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr api_pub;
    std::string mode_;
    std::string sn_;
    std::string area_id_;
    std::string map_id_;
    std::string plan_id_;
    std::string task_id_;
    TcpClient client_;
    int point_cloud_count = 0;
    std::unordered_map<std::string, MsgHandler> msgHandlers;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_loc_pub;  //重定位点
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub;  //目标点
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr mode_pub;  //模式切换
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr max_speed_pub; 
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr manual_cmd_vel_pub;
    rclcpp::Client<nav2_msgs::srv::Locate>::SharedPtr local_client;
    //发布者 发布遥控器的话题
    rclcpp::Publisher<unitree_go::msg::WirelessController>::SharedPtr wireless_controller_pub_;
    // 订阅者成员变量
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
    //geometry_msgs/msg/PoseWithCovarianceStamped
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_relocal_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_local_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_gps_add;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_arrive_goal;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_pcd_mapping_node_ready_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_localization_node_ready_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_topogrid_node_ready_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_navigation_node_ready_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr task_completed_sub;
    //rtk数据订阅
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_subscriber_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr switch_sub_;
    //地图订阅者
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscriber_;
    //相机订阅
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_subscriber_;
    //rtk数据订阅
    // rclcpp:Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_subscriber_;
    //导航客户端
    rclcpp_action::Client<Nav2_client>::SharedPtr goal_client_;
    rclcpp_action::ClientGoalHandle<Nav2_client>::SharedPtr current_goal_handle_;
    geometry_msgs::msg::Twist manual_cmd_vel_twist;
    //创建导航目标点
    rclcpp_action::Client<Nav2_client>::SendGoalOptions goal_options_;
    rclcpp::TimerBase::SharedPtr timer_; //负责上报故障信息
    rclcpp::TimerBase::SharedPtr error_check_timer_; //负责检查各个传感器状态
    int updateBusy = 0;
    int bevFlag = 0;
    float voxel_leaf_size_ = 0.2; 
    double roll_, pitch_, yaw_;
    int heart_cnt = 0;
    int cxjms = 0;
    std::string ready_status = "not_ready";
    // bool lidar_fixed = true;
    //机器人模式
    // 定义机器人模式的枚举类型
    enum RobotMode
    {
        IDLE,
        AUTO,      // 自动模式
        MANUAL,    // 手动模式
    };
    //------------------------------------------------------------------------
    //------------------------------------------------------------------------
    //这里的函数都运用于一条路径开始启动前的检查
    //检测起点是否在障碍物内
    bool NavigationHealthMonitor::checkStartInObstacle(const geometry_msgs::msg::PoseStamped& start)
    {
        unsigned int mx, my;
        if(!global_costmap_->worldToMap(start.pose.position.x,
                                        start.pose.position.y,
                                        mx, my))
        {
            return false; // 超出地图范围用 checkStartOutOfMap 检测
        }
        //获取对应栅格的代价值
        unsigned char cost = global_costmap_->getCost(mx, my);
        //如果代价值大于等于 INSCRIBED_INFLATED_OBSTACLE，说明起点在障碍物内
        return cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    }
    //检测起点是否在地图外
    bool NavigationHealthMonitor::checkStartOutOfMap(const geometry_msgs::msg::PoseStamped& start)
    {
        unsigned int mx, my;
        return !global_costmap_->worldToMap(start.pose.position.x,
                                            start.pose.position.y,
                                            mx, my);
    }
    //检测目标点是否在障碍物内
    bool NavigationHealthMonitor::checkGoalInObstacle(const geometry_msgs::msg::PoseStamped& goal)
    {
        unsigned int mx, my;
        if(!global_costmap_->worldToMap(goal.pose.position.x,
                                        goal.pose.position.y,
                                        mx, my))
            return false; 

        unsigned char cost = global_costmap_->getCost(mx, my);
        return cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    }
    //检测目标点是否在地图外
    bool NavigationHealthMonitor::checkGoalOutOfMap(const geometry_msgs::msg::PoseStamped& goal)
    {
        unsigned int mx, my;
        return !global_costmap_->worldToMap(goal.pose.position.x,
                                            goal.pose.position.y,
                                            mx, my);
    }
    //目标终点不可达检测
    bool NavigationHealthMonitor::checkGoalUnreachable(const nav_msgs::msg::Path& path)
    {
        return path.poses.empty();
    }
    //------------------------------------------------------------------------
    bool checkMapEmpty()
    {
        if(!map_received_)
            return true;

        if(last_map_.info.width == 0 ||
        last_map_.info.height == 0)
            return true;

        return false;
    }
    bool checkMapTimeout()
    {
        if(!map_received_)
            return true;

        auto now = std::chrono::steady_clock::now();

        auto dt = std::chrono::duration_cast<std::chrono::seconds>(
            now - last_map_time_);

        if(dt.count() > 3)
            return true;

        return false;
    }
    bool checkCovariance()
    {
       double pos_var = cov_x_ + cov_y_;

       if (pos_var > 0.3 || cov_yaw_ > 0.5)
       {return true;}

        return false; 
    }
    bool checkTfJump()
    {
        geometry_msgs::msg::TransformStamped tf_now;
        try
        {
            tf_now = tf_bufffer_.lookupTransform("map", "odom", tf2::TimePointZero);
        }
        catch(...)
        {
            std::cerr << "Error occurred while looking up transform" << '\n';
        }
        double dx = tf_now.transform.translation.x - prev_tf_.transform.translation.x;
        double dy = tf_now.transform.translation.y - prev_tf_.transform.translation.y;
        double jump = sqrt(dx * dx + dy * dy);
        prev_tf_ = tf_now;
        if (jump > 0.5)
        {return true;}
        return false;
    }
    //相机订阅回调
    void cameraCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        //如果持续3s收不到相机消息就认为发生了故障
        std::lock_guard<std::mutex> lock(image_time_mutex_);
        last_image_time_ = std::chrono::steady_clock::now(); 
    }
    // 选择初始模式
    RobotMode current_mode = AUTO; 
    //这里做判断 雷达数据是否正常 imu 相机 gnss
    void sendFaultReport(RobotFault fault)
    {
        //函数参数为机器人错误结构体
        //这里利用结构体组织上行报文发送即可
        /*
            错误上行报文结构体
            "cid": "123456789",							// string 机器狗设备标识
            "falutId": "",                              // string 故障id
            "falutCode": "F001",						// string 故障编码
            "falutName": "",							// string 故障名称
            "faultLevel": "", 							// string 故障等级，1: 轻微，2: 严重，3: 致命
            "belongModule": "",							// string 故障所属的模块，通常分为
                                                                //	perception: 感知
                                                                //	mappingLocalization: 建图定位  																
                                                                //	perceptionMappingLocalization: 感知建图定位
                                                                //	fullModule: 全模块
                                                                //  planning: 规划
                                                                //  underHardware: 底层硬件
            "relatedStatusField":"" 					// string 关联状态字段	       	   					
        */
        json response;
        response["path"] = "fault_report";
        response["code"] = "00";
        json data;
        data["cid"] = get_sn();
        data["faultId"] = fault.faultId;
        data["faultCode"] = fault.faultCode;
        data["faultName"] = fault.faultName;
        data["faultLevel"] = fault.level;
        data["belongModule"] = ModuleToString(fault.module);
        data["relatedStatusField"] = RelatedStatusFieldToString(fault.relatedField);
        response["data"] = data;
        std::cout<<response.dump(4)<<std::endl;
        send(response.dump());
    }
    
    void sendFaultClear(RobotFault fault)
    {
        //组织修复的报文
        /*
            "path":"falut_release", 					    // string 指令标识
            "code": "00"
            "data": {
                "cid": "123456789",							// string 机器狗设备标识
                "falutId": "",                              // string 故障id
                "falutCode": "F001"						    // string 故障编码
            }
        */
        json response;
        response["path"] = "fault_release";
        response["code"] = "00";
        json data;
        data["cid"] = get_sn();
        data["faultId"] = fault.faultId;
        data["faultCode"] = fault.faultCode;
        response["data"] = data;
        std::cout<<response.dump(4)<<std::endl;
        send(response.dump());
    }
    void BatteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg)
    {
        //如果电量小于40% 那么就抛出低电量警告
        if(msg->percentage<=0.4)
        {
            fault_manager_.raiseFault("F026");
        }
        else
        {
            fault_manager_.clearFault("F026");
        }
    }
    void ImuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(imu_time_mutex_);
        last_imu_time_ = std::chrono::steady_clock::now();
    }
    bool imuDataEmpty()
    {
        std::lock_guard<std::mutex> lock(imu_time_mutex_);
        if (std::chrono::steady_clock::now() - start_time_ < std::chrono::seconds(3)) {return false;}
        if (last_imu_time_ == std::chrono::steady_clock::time_point{}) 
        {
            // 从未收到过imu数据
            return true;
        }

        auto now = std::chrono::steady_clock::now();
        auto dt  = std::chrono::duration_cast<std::chrono::seconds>(now - last_imu_time_);
        // std::cout<<"dt为"<<dt.count()<<std::endl;
        return dt.count() > 3;
    }
    void GpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(gps_time_mutex_);
        last_gps_time_ = std::chrono::steady_clock::now();
        if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX) 
        {  
            // 可选：打印调试信息
            RCLCPP_INFO(node_->get_logger(), "GPS 固定解已锁定");
            fault_manager_.clearFault("F004");
        } 
        else 
        {
            //非固定解那么就提出错误F004
            fault_manager_.raiseFault("F004");        
        }
    }
    bool gpsDataEmpty()
    {
        std::lock_guard<std::mutex> lock(gps_time_mutex_);
        if (std::chrono::steady_clock::now() - start_time_ < std::chrono::seconds(3)) {return false;}
        if (last_gps_time_ == std::chrono::steady_clock::time_point{}) 
        {
            // 从未收到过相机数据
            return true;
        }

        auto now = std::chrono::steady_clock::now();
        auto dt  = std::chrono::duration_cast<std::chrono::seconds>(now - last_gps_time_);
        std::cout<<"dt为"<<dt.count()<<std::endl;
        return dt.count() > 3;
    }
    // bool sensorDataEmpty(std::mutex & time_mutex,const std::chrono::steady_clock::time_point & last_time,int timeout_sec)
    // {
    //     std::lock_guard<std::mutex> lock(time_mutex);

    //     if (last_time == std::chrono::steady_clock::time_point{})
    //     {
    //         // 从未收到过该传感器数据
    //         return true;
    //     }

    //     auto now = std::chrono::steady_clock::now();
    //     auto dt  = std::chrono::duration_cast<std::chrono::seconds>(now - last_time);

    //     return dt.count() > timeout_sec;
    // }

    //传入一个mutex 和 last_sensor_time_
    bool cameraDataEmpty()
    {
        std::lock_guard<std::mutex> lock(image_time_mutex_);
        if (std::chrono::steady_clock::now() - start_time_ < std::chrono::seconds(3)) {return false;}
        if (last_image_time_ == std::chrono::steady_clock::time_point{}) 
        {
            // 从未收到过相机数据
            return true;
        }

        auto now = std::chrono::steady_clock::now();
        auto dt  = std::chrono::duration_cast<std::chrono::seconds>(now - last_image_time_);

        return dt.count() > 3;
    }
    void error_check()
    {
        check_fault(cameraDataEmpty(), "F001"); //摄像头数据丢失
        check_fault(lidarDataEmpty(),  "F005"); //雷达数据丢失
        check_fault(gpsDataEmpty(),"F003"); //gps数据丢失
        check_fault(imuDataEmpty(),"F008"); //imu数据丢失
        //只有两者同时满足才认为定位失败
        check_fault(checkCovariance() && checkTfJump(),"F012"); //定位丢失
        //两者满足其一就认为地图数据异常
        check_fault(checkMapEmpty()||checkMapTimeout(),"F017"); //地图数据异常
    }
    void check_fault(bool condition, const std::string& code)
    {
        if (condition)
            fault_manager_.raiseFault(code);
        else
            fault_manager_.clearFault(code);
    }
    //真正上报故障信息的函数
    void evaluate()
    {
        //取出当前的存储的故障事件
        auto events = fault_manager_.consumeFaultEvents();
        for(const auto&e:events)
        {
            //如果是激活状态 则发送故障上报
            if(e.type == FaultState::ACTIVE)
            {
                //故障上行报文
                sendFaultReport(e.fault);
            }
            else
            {
                //修复故障上行报文
                sendFaultClear(e.fault);
            }
        }
    }
    RobotMode stringToMode(const std::string& str)
    {
        if (str == "manual")
            return MANUAL;
        else if (str == "auto")
            return AUTO;
        else if (str == "idle")
            return IDLE;
        else
            return AUTO; // 默认返回手动模式
    }
    void amclPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        odom_msg.pose.pose.position.x = msg->pose.pose.position.x;
        odom_msg.pose.pose.position.y = msg->pose.pose.position.y;
        odom_msg.pose.pose.position.z = msg->pose.pose.position.z;

        odom_msg.pose.pose.orientation.x = msg->pose.pose.orientation.x;
        odom_msg.pose.pose.orientation.y = msg->pose.pose.orientation.y;
        odom_msg.pose.pose.orientation.z = msg->pose.pose.orientation.z;
        odom_msg.pose.pose.orientation.w = msg->pose.pose.orientation.w;
        //这里要对机器人的协方差进行处理 如果协方差过大 那么就认为定位不准 反之则认为定位正常
        cov_x = msg->pose.covariance[0];
        cov_y = msg->pose.covariance[7];
        cov_yaw = msg->pose.covariance[35];
    }
    bool waitForFilesReady(const std::vector<std::string>& file_paths, int timeout_seconds = 30) {
        RCLCPP_INFO(node_->get_logger(), "等待文件生成完毕...");
        auto start_time = std::chrono::steady_clock::now();
        
        while (true) {
            bool all_ready = true;
            for (const auto& path : file_paths) {
                if (!fs::exists(path)) {
                    RCLCPP_DEBUG(node_->get_logger(), "文件不存在: %s", path.c_str());
                    all_ready = false;
                    break;
                }
                
                if (fs::file_size(path) == 0) {
                    RCLCPP_DEBUG(node_->get_logger(), "文件大小为0: %s", path.c_str());
                    all_ready = false;
                    break;
                }
                
                auto file_time = fs::last_write_time(path);
                auto now = fs::file_time_type::clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::seconds>(now - file_time);
                if (duration.count() > 2) {
                    RCLCPP_DEBUG(node_->get_logger(), "文件可能不是最新的: %s (修改时间: %ld秒前)", 
                                path.c_str(), duration.count());
                }
            }
            
            if (all_ready) {
                RCLCPP_INFO(node_->get_logger(), "所有文件就绪");
                return true;
            }
            
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::steady_clock::now() - start_time);
            if (elapsed.count() >= timeout_seconds) {
                RCLCPP_WARN(node_->get_logger(), "等待文件超时 (%d秒)", timeout_seconds);
                return false;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    }
    int point_seq = 0;
    //实时点云
    void uploadPCDThread(const std::string &filename) {
        updateBusy = 1;

        std::string url = yln_file_upload(URL_FILE_UPLOAD, filename);
        //RCLCPP_INFO(node_->get_logger(), "url->%s", url.c_str());

        try {
            json response;
            response["path"] = "upload_realtime_point_cloud";
            response["code"] = "00";
            json data;
            std::string download_url = URL_FILE_DOWNLOAD;
            download_url += url;
            data["url"] = download_url;
            data["cid"] = get_sn();
            response["data"] = data;
            send(response.dump());
            std::cout <<"实时推送pcd"<<response.dump() << std::endl;
        }
        catch (const std::exception& e) {
            std::cerr << "解析错误: " << e.what() << std::endl;
        }
        updateBusy = 0;
    }
    void uploadPGMThread(const std::string &filename)
    {
         std::string url = yln_file_upload(URL_FILE_UPLOAD, filename);
        // RCLCPP_INFO(node_->get_logger(), "url->%s", url.c_str());

        try 
        {
            // # 上行报文
            // {
            //     "path": "upload_realtime_map", //string	指令标识
            //     "code": "00",
            //     "data": {
            //         "url": "url/",//stringpgm文件上传文件服务器返回地址
            //         "cid": "123456789",							// string	设备序列号
            //     }
            // }
            json response;
            response["path"] = "upload_realtime_map";
            response["code"] = "00";
            json data;
            std::string download_url = URL_FILE_DOWNLOAD;
            download_url += url;
            data["url"] = download_url;
            data["cid"] = get_sn();
            response["data"] = data;
            send(response.dump());
            std::cout << response.dump() << std::endl;
        }
        catch (const std::exception& e) 
        {
            std::cerr << "解析错误: " << e.what() << std::endl;
        }
    }
    std::mutex pcdFileMutex;
    std::mutex mapFileMutex;
    //将普通的posestamped 转换为带协方差的
    geometry_msgs::msg::PoseWithCovarianceStamped toPoseWithCov(const geometry_msgs::msg::PoseStamped& pose_stamped)
    {
        geometry_msgs::msg::PoseWithCovarianceStamped pose_cov;
        pose_cov.header = pose_stamped.header;
        pose_cov.pose.pose = pose_stamped.pose;
        pose_cov.pose.covariance.fill(0.0);
        pose_cov.pose.covariance[0] = 0.25;
        pose_cov.pose.covariance[7] = 0.25;
        pose_cov.pose.covariance[35] = 0.06853891945200942;
        return pose_cov;
    }
    void savePCDThread(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, const std::string &filename)
    {
        std::lock_guard<std::mutex> lock(pcdFileMutex);

        if (pcl::io::savePCDFileBinary(filename, *cloud) == -1)
        {
            std::cerr << "Error saving PCD file: " << filename << std::endl;
            return;
        }

        std::cout << "PCD saved: " << filename << std::endl;

        // 保存成功后，启动上传线程
        std::thread(&TcpSocketClientSingleton::uploadPCDThread, this, filename).detach();
    }
    //保存地图的线程
    void saveMapThread(const nav_msgs::msg::OccupancyGrid::SharedPtr msg, const std::string &map_pgm_path)
    {
        std::lock_guard<std::mutex> lock(mapFileMutex);
        //保存操作
         // 保存操作 - 将OccupancyGrid保存为PGM文件
        try 
        {
            // 1. 保存PGM文件
            std::ofstream pgm_file(map_pgm_path, std::ios::binary);
            if (!pgm_file.is_open()) 
            {
                std::cerr << "Failed to open PGM file: " << map_pgm_path << std::endl;
                return;
            }
            
            // PGM文件头
            pgm_file << "P5\n";
            pgm_file << "# CREATOR: TcpSocketClient map_saver\n";
            pgm_file << msg->info.width << " " << msg->info.height << "\n";
            pgm_file << "255\n";
            
            // 写入图像数据
            for (size_t y = 0; y < msg->info.height; ++y) 
            {
                for (size_t x = 0; x < msg->info.width; ++x)
                {
                    // 计算索引（PGM通常从左上角开始，OccupancyGrid从左下角开始）
                    size_t src_index = (msg->info.height - 1 - y) * msg->info.width + x;
                    int8_t value = msg->data[src_index];
                    
                    // 将OccupancyGrid值转换为PGM灰度值
                    // -1: 未知区域 -> 127 (灰色)
                    // 0: 空闲区域 -> 255 (白色)
                    // 100: 障碍物 -> 0 (黑色)
                    uint8_t pixel_value;
                    if (value == -1)
                    {
                        pixel_value = 127; // 未知区域
                    } 
                    else if (value == 0)
                    {
                        pixel_value = 255; // 空闲区域
                    } 
                    else 
                    {
                        // 根据占用概率线性映射到0-254
                        pixel_value = static_cast<uint8_t>(254 - (value * 254 / 100));
                    }
                    
                    pgm_file.write(reinterpret_cast<const char*>(&pixel_value), 1);
                }
            }
            pgm_file.close();
            std::cout << "Map saved successfully: " << map_pgm_path << std::endl;
        }
        catch (const std::exception& e) 
        {
        std::cerr << "Error saving map: " << e.what() << std::endl;
        return;
        }
        //保存完成之后再上传
        std::thread(&TcpSocketClientSingleton::uploadPGMThread,this,map_pgm_path).detach();
    }
    bool lidarDataEmpty()
    {
        std::lock_guard<std::mutex> lock(lidar_mutex_);

        if (last_msg_lidar == std::chrono::steady_clock::time_point{}) 
        {
            // 从未收到过雷达数据
            return true;
        }

        auto now = std::chrono::steady_clock::now();
        auto dt  = std::chrono::duration_cast<std::chrono::seconds>(now - last_msg_lidar);

        return dt.count() > 3;
    }
    void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // RCLCPP_INFO(rclcpp::get_logger("pointcloud_subscriber"),
        //             "Received point cloud: width=%u height=%u",
        //             msg->width, msg->height);
        std::lock_guard<std::mutex> lock(lidar_mutex_);
        prev_lidar_stamp = last_msg_lidar; 
        last_msg_lidar = std::chrono::steady_clock::now();
        // lidar_received = true;
        //计算两帧雷达数据的时间差
        auto dt = std::chrono::duration_cast<std::chrono::milliseconds>(last_msg_lidar - prev_lidar_stamp).count()/1000.0;
        // std::cout<<"dt:"<<dt<<std::endl;
        if((dt - 0.1)/0.1 >0.05 && (dt - 0.1)/0.1 <0.1)
        {
           //我想做一个次数统计
           drop_cnt_++;
           if(drop_cnt_ >=DROP_THRESHOLD && !drop_fault_reported_)
           {
               //上报丢包故障
               std::cout<<"点云数据丢包故障上报"<<std::endl;
               fault_manager_.raiseFault("F006");
               drop_fault_reported_ = true;
           }
        }
        else if((dt - 0.1)/0.1 >=0.1)
        {
            drop_cnt_serve++;
            if(drop_cnt_serve>=DROP_THRESHOLD)
            {
                //点云数据严重丢失 直接上报故障
                std::cout<<"点云数据严重丢失故障上报"<<std::endl;
                fault_manager_.raiseFault("F007");
            }
        }
        else
        {
            normal_cnt_++;
            if (normal_cnt_ >= NORMAL_STABLE_THRESHOLD) 
            {
                //std::cout<<"点云数据正常，丢包计数清零"<<std::endl;
                fault_manager_.clearFault("F006");
                fault_manager_.clearFault("F007");
                drop_cnt_ = 0;
                drop_cnt_serve = 0;
                drop_fault_reported_ = false;
                normal_cnt_ = 0;
            }
        }

        if (bevFlag)
        {
            if (rclcpp::ok())
            {
                point_cloud_count++;
                if ((point_cloud_count % 60 == 0) && (client_.isConnected()))
                {
                    point_cloud_count = 0;
                    if (updateBusy == 1) return;
                    updateBusy = 1;

                    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
                    pcl::fromROSMsg(*msg, *cloud);

                    if (cloud->empty())
                    {
                        printf("Received empty point cloud!\r\n");
                        return;
                    }

                    // 体素滤波降采样
                    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
                    pcl::VoxelGrid<pcl::PointXYZ> voxel;
                    voxel.setInputCloud(cloud);
                    voxel.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
                    voxel.filter(*filtered);

                    if (!fs::exists(LOCAL_MAPS_DIR))
                    {
                        fs::create_directories(LOCAL_MAPS_DIR);
                    }

                    std::string filename = std::string(LOCAL_MAPS_DIR) + "/cloud_map_D.pcd";
                    // 启动异步线程保存 PCD
                    std::cout<<"我启动了保存并且上传pcd文件的线程"<<std::endl;
                    std::thread(&TcpSocketClientSingleton::savePCDThread, this, filtered, filename).detach();
                }
            }
        }
    }
    //回调地图
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        if(map_up_load_flag)//如果地图上传的标志被打开
        {
            map_upload_count++;
            std::cout<<"map_upload_count"<<map_upload_count<<std::endl;
            if (map_upload_count >= MAP_UPLOAD_THRESHOLD) 
            {
                map_upload_count = 0;  // 重置计数器
                if(rclcpp::ok())//如果节点还在运行
                {
                    //如果存在地图
                    if (!fs::exists(LOCAL_MAPS_DIR))
                    {
                        fs::create_directories(LOCAL_MAPS_DIR);
                    }
                    //需要上传地图的路径
                    std::string map_pgm_path = std::string(LOCAL_MAPS_DIR) + "/real_map.pgm";
                    //开辟新的线程保存地图
                    std::thread(&TcpSocketClientSingleton::saveMapThread, this, msg, map_pgm_path).detach();
                }
            }
        }
        //如果导航被启动了 就开始持续监测地图的健康
        if(nav_started_)
        {
            last_map_ = *msg;
            map_received_ = true;
            last_map_time_ = std::chrono::steady_clock::now();
        }
    }
    void quaternionToEuler(const geometry_msgs::msg::Quaternion &quat) {
        tf2::Quaternion q(
            quat.x,
            quat.y,
            quat.z,
            quat.w);
        tf2::Matrix3x3 m(q);
        m.getRPY(roll_, pitch_, yaw_);

        // RCLCPP_INFO(rclcpp::get_logger("quaternionToEuler"),
        //             "Roll: %f, Pitch: %f, Yaw: %f", roll_, pitch_, yaw_);
    }
    //odomCallback
    
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // RCLCPP_INFO(node_->get_logger(), "Got odometry pose: x=%.2f y=%.2f", 
        //             msg->pose.pose.position.x, msg->pose.pose.position.y);

        geometry_msgs::msg::Quaternion quat;

        odom_msg.header.stamp = node_->now();          // ROS2 获取当前时间
        odom_msg.header.frame_id = "odom";            // 坐标系定义

        // odom_msg.pose.pose.position.x = msg->pose.pose.position.x;
        // odom_msg.pose.pose.position.y = msg->pose.pose.position.y;
        // odom_msg.pose.pose.position.z = msg->pose.pose.position.z;

        // odom_msg.pose.pose.orientation.x = msg->pose.pose.orientation.x;
        // odom_msg.pose.pose.orientation.y = msg->pose.pose.orientation.y;
        // odom_msg.pose.pose.orientation.z = msg->pose.pose.orientation.z;
        // odom_msg.pose.pose.orientation.w = msg->pose.pose.orientation.w;

        odom_msg.twist.twist.linear.x = msg->twist.twist.linear.x;
        odom_msg.twist.twist.linear.y = msg->twist.twist.linear.y;
        odom_msg.twist.twist.linear.z = msg->twist.twist.linear.z;

        odom_msg.twist.twist.angular.x = msg->twist.twist.angular.x;
        odom_msg.twist.twist.angular.y = msg->twist.twist.angular.y;
        odom_msg.twist.twist.angular.z = msg->twist.twist.angular.z;

        // quat.x = odom_msg.pose.pose.orientation.x;
        // quat.y = odom_msg.pose.pose.orientation.y;
        // quat.z = odom_msg.pose.pose.orientation.z;
        // quat.w = odom_msg.pose.pose.orientation.w;

        // quaternionToEuler(quat);
    }
    void mode_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        //这里不断的赋值为我的成员变量
        this->mode_ = msg->data;
    }
    //任务完成  
    void task_completed_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "task_completed_callback接收到的布尔消息值为: %d", msg->data);

        json j;
        j["path"] = "task_completed";
        j["code"] = "00";
        json data;
        data["cid"] = get_sn();          
        data["taskId"] = get_task_id();      
        j["data"] = data;
        std::cout << j.dump(4) << std::endl;
        send(j.dump());  
    }

    void RelocalCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "RelocalCallback接收到的布尔消息值为: %d", msg->data);
        //固定搭配
        json j;
        j["path"] = "relocalize_status";

        json data;
        if (msg->data) {
            std::cout << "relocal ok" << std::endl;
            data["status"] = true;
        } else {
            std::cout << "relocal fail" << std::endl;
            data["status"] = false;
        }
        data["mapId"] = get_map_id(); 
        data["cid"] = get_sn(); 
        // data["area_id"] = get_area_id(); 
        j["data"] = data;
        std::cout << j.dump(4) << std::endl;
        send(j.dump());
    }

    void LocalCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "LocalCallback接收到的布尔消息值为: %d", msg->data);

        json j;
        j["path"] = "localize_status";

        json data;
        if (msg->data) {
            std::cout << "local ok" << std::endl;
            data["status"] = true;
        } else {
            std::cout << "local fail" << std::endl;
            data["status"] = false;
        }
        data["mapId"] = get_map_id(); 
        data["cid"] = get_sn(); 
        // data["area_id"] = get_area_id(); 
        j["data"] = data;
        std::cout << j.dump(4) << std::endl;
        send(j.dump());
    }

    void GpsAddCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "GpsAddCallback接收到的布尔消息值为: %d", msg->data);

        json j;
        j["path"] = "rtk_fusion_status";

        json data;
        if (msg->data) {
            std::cout << "gps add ok" << std::endl;
            data["status"] = true;
        } else {
            std::cout << "gps add fail" << std::endl;
            data["status"] = false;
        }
        data["map_id"] = get_map_id(); 
        data["cid"] = get_sn(); 
        // data["area_id"] = get_area_id(); 
        j["data"] = data;
        std::cout << j.dump(4) << std::endl;
        send(j.dump());
    }

    void ArriveCallback(const std_msgs::msg::Int8::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "ArriveCallback接收到的布尔消息值为: %d", msg->data);

        json j;
        j["path"] = "goal_reached";
        json data;
        std::cout << "arrive ok" << std::endl;
        data["status"] = true;
        data["map_id"] = get_map_id(); 
        data["cid"] = get_sn(); 
        // data["area_id"] = get_area_id(); 
        j["data"] = data;
        std::cout << j.dump(4) << std::endl;
        send(j.dump());

        onTaskCompleted();
    }

    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        if(plan_flag == false)
        {
            RCLCPP_INFO(node_->get_logger(),"我被回调了");   
            // createUploadPath(*msg);
            json path_json;

            // 可选：你需要在 ROS2 中实现 simplifyPath 函数或略过这步
            const auto &poses = msg->poses;
            nav_msgs::msg::Path simplified_path = simplifyPath(poses, 10);
            // const auto &simplified_path = poses; // 简化处理

            path_json["path"] = "upload_path";
            json data;
            data["map_id"] = get_map_id();
            data["cid"] = get_sn();
            // data["area_id"] = get_area_id();
            data["frame_id"] = msg->header.frame_id;

            data["waypoints"] = json::array();
            for (size_t i = 0; i < simplified_path.poses.size(); ++i) {
                const auto &pose = simplified_path.poses[i];
                json waypoint;
                waypoint["seq"] = static_cast<int>(i);
                nlohmann::json pos_json;
                pos_json["x"] = pose.pose.position.x;
                pos_json["y"] = pose.pose.position.y;
                pos_json["z"] = pose.pose.position.z;
                waypoint["position"] = pos_json;

                nlohmann::json ori_json;
                ori_json["x"] = pose.pose.orientation.x;
                ori_json["y"] = pose.pose.orientation.y;
                ori_json["z"] = pose.pose.orientation.z;
                ori_json["w"] = pose.pose.orientation.w;
                waypoint["orientation"] = ori_json;
                
                data["waypoints"].push_back(waypoint);
            }
            path_json["data"] = data;
            send(path_json.dump());
            plan_flag = true;
        }
        else
        {
            return ;
        }

    }

    struct Orientation {
        double w, x, y, z;
    };
    struct TargetPoint {
        double x, y, z;
        Orientation orientation;
        double timeout;
    };
    
    nav_msgs::msg::Odometry odom_msg;
    //ntrip
    struct NRTKConfig {
        std::string server_ip;
        std::string port;
        std::string mount_point;
        std::string username;
        std::string password;
    };
    NRTKConfig nRTKConfig;

    struct RemoteControl {
        std::string db;   //up|down
        std::string xb;   //left|right
        std::string fx;   //up|down|left|right
    };
    RemoteControl remoteControl;

    struct TcpConfig {
        std::string ip; 
        int port; 
    };

    // 读取配置
    TcpConfig loadTcpConfig(const std::string& path) {
        TcpConfig cfg;
        YAML::Node config = YAML::LoadFile(path);
        cfg.ip = config["ip"].as<std::string>();
        cfg.port = config["port"].as<int>();
        return cfg;
    }

    TcpConfig tcpConfig;

    // 保存配置
    void saveTcpConfig(const TcpConfig& cfg, const std::string& path) {
        YAML::Node config;
        config["ip"] = cfg.ip;
        config["port"] = cfg.port;

        std::ofstream fout(path);
        fout << config;  // yaml-cpp 会自动格式化
    }


    struct CameraConfig {
        std::string qzsxt; // 前置摄像头地址
        std::string hzsxt; // 后置摄像头地址
    };

    // 读取配置
    CameraConfig loadConfig(const std::string& path) {
        CameraConfig cfg;
        YAML::Node config = YAML::LoadFile(path);
        cfg.qzsxt = config["qzsxt"].as<std::string>();
        cfg.hzsxt = config["hzsxt"].as<std::string>();
        return cfg;
    }

    CameraConfig cameraConfig;

    // 保存配置
    void saveConfig(const CameraConfig& cfg, const std::string& path) {
        YAML::Node config;
        config["qzsxt"] = cfg.qzsxt;
        config["hzsxt"] = cfg.hzsxt;

        std::ofstream fout(path);
        fout << config;  // yaml-cpp 会自动格式化
    }

    TcpSocketClientSingleton() = default;
    ~TcpSocketClientSingleton() = default;
    TcpSocketClientSingleton(const TcpSocketClientSingleton&) = delete;
    TcpSocketClientSingleton& operator=(const TcpSocketClientSingleton&) = delete;

    //导航多目标点
    std::vector<TargetPoint> target_points_;
    bool task_running_ = false;
    size_t current_index_ = 0;
    int nav_timeoutTime = 0;
    int nav_large_val = 1;

    //包管理
    // 定义包类型枚举
    enum PkgType {
        PKG_TYPE_RTK,
        PKG_TYPE_BASE,  //底盘
        PKG_TYPE_LIDAR,
        PKG_TYPE_MAPPING,
        PKG_TYPE_GRID,
        PKG_TYPE_LOCALIZATION,
        PKG_TYPE_NAVIGATION,
        PKG_TYPE_ALL,
    };

    // 定义节点配置结构体
    struct PkgConfig {
        std::string path;
        std::string pkg_name;
        std::vector<std::string> node_name;
        std::string launch_file;
        std::string script_path;
        std::string launch_param;
        std::string script_param;
    };

    // 自定义比较函数，用于 std::map 对比 PkgType
    struct PkgTypeCompare {
        bool operator()(const PkgType lhs, const PkgType rhs) const {
            return static_cast<int>(lhs) < static_cast<int>(rhs); // 通过枚举值的整数值来比较
        }
    };

    std::map<PkgType, PkgConfig, PkgTypeCompare> pkg_configs;

    // 从 YAML 中解析包配置
    PkgConfig parsePkgConfig(const YAML::Node& node) {
        PkgConfig config;
        config.path = node["path"].as<std::string>();
        config.pkg_name = node["pkg_name"].as<std::string>();
        config.node_name = node["node_name"].as<std::vector<std::string>>();
        config.launch_file = node["launch_file"].as<std::string>();
        config.script_path = node["script_path"].as<std::string>();
        config.launch_param = node["launch_param"].as<std::string>();
        config.script_param = node["script_param"].as<std::string>();
        return config;
    }

    // 将 YAML 中的包配置添加到 map 中
    void loadConfigFromYAML(const std::string& yaml_file, 
                            std::map<PkgType, PkgConfig, PkgTypeCompare>& pkg_configs) 
    {
        // 加载 YAML 文件
        YAML::Node config = YAML::LoadFile(yaml_file);
        // 遍历 YAML 中的节点，解析并添加到 map 中
        for (YAML::const_iterator it = config.begin(); it != config.end(); ++it) 
        {
            std::string name = it->first.as<std::string>();
            // 判断节点的类型并映射到对应的 PkgType
            PkgType pkg_type;
            if (name == "pkg_rtk") 
            {
                pkg_type = PKG_TYPE_RTK;
            } else if (name == "pkg_base") 
            {
                pkg_type = PKG_TYPE_BASE;
            } else if (name == "pkg_lidar") 
            {
                pkg_type = PKG_TYPE_LIDAR;
            } else if (name == "na_mapping") 
            {
                pkg_type = PKG_TYPE_MAPPING;
            } else if (name == "topological_grid") 
            {
                pkg_type = PKG_TYPE_GRID;
            } else if (name == "na_localization") 
            {
                pkg_type = PKG_TYPE_LOCALIZATION;
            } else if (name == "NR_Navigation") 
            {
                pkg_type = PKG_TYPE_NAVIGATION;
            } else {
                std::cerr << "Unknown name type: " << name << std::endl;
                continue;
            }
            // 解析节点配置并添加到 map 中
            PkgConfig pkg_config = parsePkgConfig(it->second);
            pkg_configs[pkg_type] = pkg_config;
        }
    }

     // 启动 ROS 包
    void startPkg(const PkgConfig& config) {
    std::string command =  "gnome-terminal -- bash -c 'source " + config.path + "/install/setup.bash; "
        "ros2 launch " + config.pkg_name + " " + config.launch_file + " " + config.launch_param + "; exec bash'" ;
        std::cout << "command " << command << std::endl;
        std::system(command.c_str());  // 执行启动命令
    }

     // 执行脚本
    void executeScript(const PkgConfig& config) {
        if (!config.script_path.empty()) {
            std::string command = "chmod 777 " + config.script_path + " " + config.script_param;
            int ret = std::system(command.c_str());  // 执行脚本
            if (ret == 0) {
                std::cout << "Command " << command << " executed successfully.\n";
            } else {
                // std::cout << "Command failed with return code: " << ret << "\n";
                std::cout << "Command " << command << " failed with return code.\n";
            }
            command = "bash -c " + config.script_path + " " + config.script_param;
            ret = std::system(command.c_str());  // 执行脚本
            if (ret == 0) {
                std::cout << "Command " << command << " executed successfully.\n";
            } else {
                // std::cout << "Command failed with return code: " << ret << "\n";
                std::cout << "Command " << command << " failed with return code.\n";
            }
        }
    }

    void stopNavNode(const std::string& node_name) 
    {
        // std::string command = "rosnode kill " + node_name;  pkill -f
        // === Nav2 相关 ===
        std::cout << "=== 停止 Nav2 导航进程 ===" << std::endl;
        std::string nav2_command =
            "pids=$(ps -ef | grep -E \"nav2_container|component_container\" | grep -v grep | awk '{print $2}');"
            "if [ -z \"$pids\" ]; then "
            "  echo \"没有找到 Nav2 导航进程\"; "
            "else "
            "  for pid in $pids; do "
            "    echo \"Killing Nav2 process PID=$pid ...\"; "
            "    kill -9 $pid; "
            "  done; "
            "  echo \"✅ 所有 Nav2 导航节点已结束\"; "
            "fi";
        std::system(nav2_command.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        // === rviz2 相关 ===
        std::cout << "=== 停止 rviz2 进程 ===" << std::endl;
        std::string rviz_command =
            "rviz_pids=$(ps -ef | grep rviz2 | grep -v grep | awk '{print $2}');"
            "if [ -z \"$rviz_pids\" ]; then "
            "  echo \"没有找到 rviz2 进程\"; "
            "else "
            "  for pid in $rviz_pids; do "
            "    echo \"Killing rviz2 process PID=$pid ...\"; "
            "    kill -9 $pid; "
            "  done; "
            "  echo \"✅ rviz2 已结束\"; "
            "fi";
        std::system(rviz_command.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    void stopNode(const std::string& node_name) {
        // std::string command = "rosnode kill " + node_name;  pkill -f
        std::string command = "pkill -f " + node_name; 
        std::system(command.c_str());  // 执行停止命令
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    bool isNodeRunning(const std::string& node_name) {
        std::stringstream command;
        command << "ros2 node list | grep " << node_name << " > /dev/null 2>&1";
        return system(command.str().c_str()) == 0;
    }

    void node_start(const PkgType& type)
    {
        try {
            const auto& pkg_config = pkg_configs.at(type);
            for (const auto& name : pkg_config.node_name) 
            {
                if (!isNodeRunning(name)) {
                    startPkg(pkg_config);
                    std::cout << "[DEBUG] Package " << pkg_config.pkg_name 
                            << " started successfully (node: " << name << ")" << std::endl;
                    break; // 启动一次就够
                }
            }
            std::this_thread::sleep_for(std::chrono::seconds(1));
        } 
        catch (const std::exception& e) 
        {
            std::cerr << "Error starting node: " << e.what() << std::endl;
        }
    }


    void node_stop(const PkgType& type) {
        try 
        {
            const auto& pkg_config = pkg_configs.at(type);
            for (const auto& name : pkg_config.node_name) 
            {
                if (!name.empty()) 
                {
                    if (isNodeRunning(name)) 
                    {
                        stopNode(name);
                    } 
                    else 
                    {
                        std::cout << "Node " << name << " is not running." << std::endl;
                    }
                }
            }
        } 
        catch (const std::exception& e) 
        {
            std::cerr << "Error stopping node: " << e.what() << std::endl;
        }
    }
        void node_stop_nav(const PkgType& type) 
    {
        try 
        {
            const auto& pkg_config = pkg_configs.at(type);
            for (const auto& name : pkg_config.node_name) 
            {
                if (!name.empty()) 
                {
                    if (isNodeRunning(name)) 
                    {
                        stopNavNode(name);
                    } 
                    else 
                    {
                        std::cout << "Node " << name << " is not running." << std::endl;
                    }
                }
            }
        } 
        catch (const std::exception& e) 
        {
            std::cerr << "Error stopping node: " << e.what() << std::endl;
        }
    }
    void printPkgConfig() {
        for (const auto& [pkg_type, config] : pkg_configs) {
            std::cout << "PkgType: " << static_cast<int>(pkg_type) << std::endl;

            std::cout << "Node Names: ";
            for (const auto& node : config.node_name) {
                std::cout << node << " ";
            }
            std::cout << std::endl;

            std::cout << "Package Name: " << config.pkg_name << std::endl;
            std::cout << "Launch File: " << config.launch_file << std::endl;
            std::cout << "Script Path: " << config.script_path << std::endl;
            std::cout << "Launch Param: " << config.launch_param << std::endl;
            std::cout << "Script Param: " << config.script_param << std::endl;
            std::cout << "----------------------------------------" << std::endl;
        }
    }

    // 模拟任务完成
    void onTaskCompleted()
    {
        if (task_running_) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Target %zu completed successfully.", current_index_ + 1);
            if (target_points_[current_index_].timeout == 0) 
            {
                target_points_[current_index_].timeout = 1.0;
            }

            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "timeout time val = %f", target_points_[current_index_].timeout);
            nav_timeoutTime = static_cast<int>(target_points_[current_index_].timeout) * nav_large_val; //10s
        }
    }

    // 发送导航命令
    void sendNavigationCommand(const TargetPoint& target)
    {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME),
            "Sending navigation command to: [x=%.2f, y=%.2f, z=%.2f, timeout=%.2f, qx=%.2f, qy=%.2f, qz=%.2f, qw=%.2f]",
            target.x, target.y, target.z, target.timeout,
            target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w);

        auto goal = Nav2_client::Goal();
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = node_->now();

        goal.pose.pose.position.x = target.x;
        goal.pose.pose.position.y = target.y;
        goal.pose.pose.position.z = target.z;

        goal.pose.pose.orientation.x = target.orientation.x;
        goal.pose.pose.orientation.y = target.orientation.y;
        goal.pose.pose.orientation.z = target.orientation.z;
        goal.pose.pose.orientation.w = target.orientation.w;

        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Publishing goal pose...");
        //切换成为我自己的发布导航
        goal_client_->async_send_goal(goal, goal_options_);
        // goal_pub->publish(goal);
    }

    // ==== 处理下一个目标点 ====
    void processNextTarget() {
        if (current_index_ >= target_points_.size()) {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "All target points processed.");
            // 非循环任务完成
            json msg;
            msg["path"] = "task_completed";
            json data;
            data["cid"] = get_sn();          
            data["mapId"] = get_map_id();      
            data["time"] = getCurrentTime();
            data["taskId"] = get_task_id();  
            // data["area_id"] = get_area_id();
            msg["data"] = data;
            //导航结束
            navigation_status = false;
            // nav_Status = "none"; 
            send(msg.dump());  
            return;
        }

        if (target_points_.empty()) {
            json msg;
            msg["path"] = "task_completed";
            json data;
            data["cid"] = get_sn();  
            data["mapId"] = get_map_id(); 
            data["taskId"] = get_task_id();   
            data["time"] = getCurrentTime();              
            // data["area_id"] = get_area_id();
            msg["data"] = data;
            navigation_status = false;
            nav_Status = "none";
            send(msg.dump());
            return;
        }
        const auto& target = target_points_[current_index_];
        //1.获取机器人当前位置作为起点
        geometry_msgs::msg::PoseStamped start_pose = getCurrentRobotPose();
        //2.检查起点是否有效
        if(checkStartOutOfMap(start_pose))
        {
            fault_manager_.raiseFault("F019");
            return;
        }
        //检查起点是否在障碍物上
        if(checkStartInObstacle(start_pose))
        {
            fault_manager_.raiseFault("F018");
            return;
        }
        geometry_msgs::msg::PoseStamped goal_pose;
        goal_pose.pose.position.x = target.x;
        goal_pose.pose.position.y = target.y;
        goal_pose.pose.position.z = target.z;
        goal_pose.pose.orientation = target.orientation;
        if(checkGoalInObstacle(goal_pose))
        {
            fault_manager_.raiseFault("F020");
            return;
        }
        if(checkGoalOutOfMap(goal_pose))
        {
            fault_manager_.raiseFault("F021");
            return;
        }
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME),
            "Processing Target %zu: [x=%.2f, y=%.2f, z=%.2f, timeout=%.2f, qx=%.2f, qy=%.2f, qz=%.2f, qw=%.2f]",
            current_index_ + 1, target.x, target.y, target.z, target.timeout,
            target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w);
        task_running_ = true;
        navigation_status = true;
        nav_Status = "runing";
        sendNavigationCommand(target);
    }
    void stopNavigation()
    {
        if (!goal_handle_future_.valid())
        {
            RCLCPP_INFO(node_->get_logger(), "无有效的导航目标可取消");
            return;
        }

        // 非阻塞获取goal_handle（避免阻塞）
        std::future_status status = goal_handle_future_.wait_for(std::chrono::milliseconds(100));
        if (status != std::future_status::ready) {
            RCLCPP_WARN(node_->get_logger(), "目标句柄未就绪，取消失败");
            return;
        }

        auto goal_handle = goal_handle_future_.get();
        if (!goal_handle) 
        {
            RCLCPP_ERROR(node_->get_logger(), "获取目标句柄失败");
            return;
        }

        // 发送取消请求，不等待响应（异步处理）
        goal_client_->async_cancel_goal(goal_handle, 
            [this](auto cancel_response) { // 取消结果回调
                if (cancel_response) {
                    RCLCPP_INFO(node_->get_logger(), "导航取消成功！");
                } else {
                    RCLCPP_ERROR(node_->get_logger(), "导航取消失败");
                }
            });

        RCLCPP_INFO(node_->get_logger(), "Sent cancel request to navigation server");
    }

    
    void startNavigation()
    {
        if (!target_points_.empty()) {
            processNextTarget();
        }
    }

    // 动态添加目标点
    void addTargetPoint(const TargetPoint &point) {
        target_points_.push_back(point);
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME),"Added new target point: [x=%.2f, y=%.2f, z=%.2f, qx=%.2f, qy=%.2f, qz=%.2f, w=%.2f timeout=%.2f]", point.x, point.y, point.z, point.orientation.x, point.orientation.y, point.orientation.z, point.orientation.w, point.timeout);
    }

    // 保存目标点到 JSON 文件
    bool saveJsonTargetPoint(const std::string& file_path) {
        nlohmann::json j;
        j["target_points"] = nlohmann::json::array();
        for (const auto& point : target_points_) {
            j["target_points"].push_back({
                {"x", point.x},
                {"y", point.y},
                {"z", point.z},
                {"orientation", {
                    {"w", point.orientation.w},
                    {"x", point.orientation.x},
                    {"y", point.orientation.y},
                    {"z", point.orientation.z}
                }},
                {"timeout", point.timeout}
            });
        }
        std::ofstream file(file_path);
        if (!file.is_open()) {
            std::cout << "Failed to open JSON file: " << file_path << std::endl;
            return false;
        }
        file << j.dump(4);  // 格式化输出，缩进4个空格
        file.close();
        std::cout << "Saved navigation task to JSON file: " << file_path << std::endl;
        return true;
    }

    // 加载 JSON 文件
    bool loadJsonTargetPoint(const std::string& file_path) {
        std::ifstream file(file_path);
        if (!file.is_open()) {
            std::cout << "Unable to open JSON file: " << file_path << std::endl;
            return false;
        }
        nlohmann::json j;
        file >> j;

        target_points_.clear();

        for (const auto& target : j["target_points"]) {
            TargetPoint point;
            point.x = target["x"];
            point.y = target["y"];
            point.z = target["z"];
            point.orientation.w = target["orientation"]["w"];
            point.orientation.x = target["orientation"]["x"];
            point.orientation.y = target["orientation"]["y"];
            point.orientation.z = target["orientation"]["z"];
            point.timeout = target["timeout"];
            target_points_.push_back(point);
            std::cout << "x: " << point.x << ", y: " << point.y << ", z: " << point.z << ", timeout: " << point.timeout << std::endl;
            std::cout << "orientation: w=" << point.orientation.w << ", x=" << point.orientation.x << ", y=" << point.orientation.y << ", z=" << point.orientation.z << std::endl;
        }
        return true;
    }

    void loadTargetPointFromJson()
    {
        if (!g_navigation_filename.empty()) {
            // 如果提供了 JSON 文件，尝试加载目标点
            if (!loadJsonTargetPoint(g_navigation_filename)) {
                std::cout << "Failed to load navigation task from JSON file. Starting with an empty target list." << std::endl;
            }
        } else {
            // 如果未提供文件路径，提示动态添加目标点
            std::cout << "No JSON file provided. Please add target points dynamically." << std::endl;
        }
    }

    void handleSlamCommand(const std::string& msg, const std::string& expectedType) 
    {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);

            //TODO 建图
            if(expectedType == "slam_start")
            {
                std::cout << "Start Bev " << std::endl; 
                map_up_load_flag = true;
                bevFlag = true;
                // node_stop(PKG_TYPE_LOCALIZATION);
                // node_start(PKG_TYPE_GRID);

                response["path"] = "slam_start";
                response["code"] = "00";
                json data;
                 // 提取字段
                data["cid"] = get_sn();
                if (j.contains("mapId")) 
                {
                    set_map_id(j["mapId"]);
                }
                data["mapId"] = get_map_id();

                response["data"] = data;

                send(response.dump());
                std::cout<<"我是应答"<<response.dump()<<std::endl;
                //结束导航 开始建图
                // node_stop(PKG_TYPE_NAVIGATION);
                // node_stop(PKG_TYPE_BASE);
                // node_start(PKG_TYPE_MAPPING);
                stopNav();
                startMapping();
            }
            else
            {
                
                response["path"] = "slam_stop";
                response["code"] = "00";
                // 提取字段
                json data;
                data["cid"] = get_sn();
                data["mapId"] = get_map_id();
                response["data"] = data;
                slam_status = false;
                send(response.dump());
                std::cout<<"我是应答"<<response.dump()<<std::endl;
                std::cout << "Stop Bev " << std::endl; 
                bevFlag = false;
                map_up_load_flag = false;
                PkgConfig pkg_config_grid = pkg_configs[PKG_TYPE_MAPPING];
                executeScript(pkg_config_grid);
                // std::this_thread::sleep_for(std::chrono::seconds(5));
                std::vector<std::string> required_files = {
                    ALG_PCD_MAPPING_DIR + "/scans.pcd",
                    ALG_PGM_DIR + "/map.pgm",
                    ALG_PGM_DIR + "/map.yaml"
                };
                
                if (!waitForFilesReady(required_files, 30)) 
                {
                    RCLCPP_WARN(node_->get_logger(), "警告: 建图文件可能未完全生成，继续执行停止流程");
                }
                //停止建图
                // node_stop(PKG_TYPE_MAPPING);
                stopMapping();
                // node_stop(PKG_TYPE_GRID);
                //停止建图后，清理目录，拷贝文件，启动定位和导航
                std::string local_maps_path = LOCAL_MAPS_DIR + "/" + get_sn() + "/" + get_map_id();
                if (!fs::exists(local_maps_path))
                {
                    fs::create_directories(local_maps_path);
                }
                else
                {
                    if (fs::exists(local_maps_path) && fs::is_directory(local_maps_path)) 
                    {
                        for (const auto& entry : fs::directory_iterator(local_maps_path)) 
                        {
                            fs::remove_all(entry.path()); // 删除文件或文件夹
                        }
                        std::cout << "目录已清空: " << local_maps_path << std::endl;
                    } 
                    else 
                    {
                        std::cout << "目录不存在: " << local_maps_path << std::endl;
                    }
                }
                MapManager::getInstance().copyPgmFile(ALG_PGM_DIR, local_maps_path);
                MapManager::getInstance().copyPcdFile(ALG_PCD_MAPPING_DIR, local_maps_path);
                // MapManager::getInstance().copyPcdFile(ALG_PCD_LOCALIZATION_DIR, local_maps_path);
                MapManager::getInstance().setCurrentMap(get_sn(), get_map_id());
                //启动导航和定位
                // node_start(PKG_TYPE_LOCALIZATION);
                // node_start(PKG_TYPE_NAVIGATION);
                //本地的文件已经准备好了
                startNav();
                 // 依次处理需要上传的文件
                std::string url_pcd = upload_file_and_get_url(local_maps_path + "/scans.pcd");
                // std::string url_txt = upload_file_and_get_url(local_maps_path + "/pose.txt");
                std::string url_pgm = upload_file_and_get_url(local_maps_path + "/map.pgm");
                std::string url_yaml = upload_file_and_get_url(local_maps_path + "/map.yaml");
                // std::string url_path = "";
                // path.txt 需要先判断是否存在
                // fs::path path_file = local_maps_path + "/path.txt";
                // if (fs::exists(path_file) && fs::is_regular_file(path_file)) 
                // {
                //     url_path = upload_file_and_get_url(path_file.string());
                // }
                // createUploadMaps(url_pcd, url_txt, url_pgm, url_yaml, url_path);
                //创建上行报文
                createUploadMaps(url_pgm, url_yaml,url_pcd);
            }
        } 
        catch (const std::exception& e) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    }

    void publish_pose(const geometry_msgs::msg::PoseStamped& pose) {
        if (goal_loc_pub) 
        {
            goal_loc_pub->publish(pose);
        } else {
            RCLCPP_WARN(node_->get_logger(), "Publisher not initialized!");
        }
    }

    void publish_manual_cmd_vel(const geometry_msgs::msg::Twist& vel) 
    {
        if (manual_cmd_vel_pub) 
        {
            manual_cmd_vel_pub->publish(vel);
        }
        else 
        {
            RCLCPP_WARN(node_->get_logger(), "Publisher not initialized!");
        }
    }

    void publish_goal(const geometry_msgs::msg::PoseStamped& pose) {
        if (goal_pub) 
        {
            goal_pub->publish(pose);
        } 
        else 
        {
            RCLCPP_WARN(node_->get_logger(), "Publisher not initialized!");
        }
    }

    void handleNavigationCommand(const std::string& msg, const std::string& expectedType) 
    {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);
            //TODO 导航启动/停止
            if(expectedType == "navigation_start")
            {
                response["path"] = "navigation_start";
                nav_started_ = true;
                slam_status = false;
                if (j.contains("planId")) {
                    set_plan_id(j["planId"]);
                }
                if (j.contains("taskId")) {
                    set_task_id(j["taskId"]);
                }
                //开始导航后,导航节点开始处理请求
                target_points_.clear();
                current_index_ = 0;
                loadTargetPointFromJson();
                startNavigation();

            }
            else
            {
                response["path"] = "navigation_stop";
                nav_started_  = false;
                slam_status = false;
                nav_Status = "none";
                if (j.contains("planId")) {
                    set_plan_id(j["planId"]);
                }
                if (j.contains("taskId")) {
                    set_task_id(j["taskId"]);
                }

                target_points_.clear();
                task_running_ = false;
                current_index_ = 0;
                // stopNavigation();
                // node_stop_nav(PKG_TYPE_NAVIGATION);
                stopNav();
                ready_status = "not_ready";
            }
            response["code"] = "00";
            // 提取字段
            json data;
            data["cid"] = get_sn();
            data["mapId"] = get_map_id();
            data["planId"] = get_plan_id();
            data["taskId"] = get_task_id();
            response["data"] = data;
            send(response.dump());
        } 
        catch (const std::exception& e) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    }

    // 上传文件并返回 URL，如果失败返回空字符串
    std::string upload_file_and_get_url(const std::string& local_path) {
        try {
            std::string url = yln_file_upload(URL_FILE_UPLOAD, local_path);
            // RCLCPP_INFO(node_->get_logger(), "url->%s", url.c_str());

            return url;
        } catch (const std::exception& e) {
            std::cerr << "解析错误: " << e.what() << std::endl;
        }
        return "";
    }

    std::string getCurrentTime() {
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S");
        return ss.str();
    }

    void initMessageHandlers() 
 {

//#pragma region  //建图
        msgHandlers["slam_start"] = [this](const std::string& msg) {
            handleSlamCommand(msg, "slam_start");
        };

        msgHandlers["slam_stop"] = [this](const std::string& msg) {
            handleSlamCommand(msg, "slam_stop");
        };

        msgHandlers["download_fusion_map"] = [this](const std::string& msg) {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
            json response;

            try {
                json j = json::parse(msg);

                // 提取字段
                response["path"] = "download_fusion_map";
                response["code"] = 0;
                json data;
                data["cid"] = get_sn();
                response["data"] = data;
                send(response.dump());

                node_stop(PKG_TYPE_MAPPING);
                // node_stop(PKG_TYPE_GRID);
                // node_stop(PKG_TYPE_LOCALIZATION);
                node_stop_nav(PKG_TYPE_NAVIGATION);
                // node_stop(PKG_TYPE_BASE);
                std::string local_maps_path = LOCAL_MAPS_DIR + "/" + get_sn() + "/" + get_map_id();
                // if (j.contains("pcdUrl")) {
                //     //TODO 下载url_pcd
                //     std::string url_pcd = j["pcdUrl"].get<std::string>();
                //     RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pcdUrl: %s", url_pcd.c_str());
                //     std::string output_file = local_maps_path + "/cloud_map.pcd";
                //     file_download(url_pcd, output_file);
                // }
                // if (j.contains("txtUrl")) {
                //     //TODO 下载url_txt
                //     std::string url_txt = j["txtUrl"].get<std::string>();
                //     RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "txtUrl: %s", url_txt.c_str());
                //     std::string output_file = local_maps_path + "/pose.txt";
                //     file_download(url_txt, output_file);
                // }
                if (j.contains("pgmUrl")) 
                {
                    //TODO 下载url_pgm
                    std::string url_pgm = j["pgmUrl"].get<std::string>();
                    RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pgmUrl: %s", url_pgm.c_str());
                    std::string output_file = local_maps_path + "/map.pgm";
                    file_download(url_pgm, output_file);
                }
                if (j.contains("yamlUrl")) {
                    //TODO 下载url_yaml
                    std::string url_yaml = j["yamlUrl"].get<std::string>();
                    RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "yamlUrl: %s", url_yaml.c_str());
                    std::string output_file = local_maps_path + "/map.yaml";
                    file_download(url_yaml, output_file);
                }
                // if (j.contains("pathUrl")) {
                //     //TODO 下载url_path
                //     std::string url_path = j["pathUrl"].get<std::string>();
                //     RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pathUrl: %s", url_path.c_str());
                //     std::string output_file = local_maps_path + "/path.txt";
                //     file_download(url_path, output_file);
                // }
                MapManager::getInstance().setCurrentMap(get_sn(), get_map_id());
                MapManager::getInstance().copyPgmFile(local_maps_path, ALG_PGM_DIR);
                // MapManager::getInstance().copyPcdFile(local_maps_path, ALG_PCD_MAPPING_DIR);
                // MapManager::getInstance().copyPcdFile(local_maps_path, ALG_PCD_LOCALIZATION_DIR);
                
                node_start(PKG_TYPE_LOCALIZATION);
                node_start(PKG_TYPE_NAVIGATION);
            } catch (const std::exception& e) {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
            }
        };

//#pragma endregion

//#pragma region  //定位
        msgHandlers["relocate_pose"] = [this](const std::string& msg) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "打印的东西是%s", msg.c_str());
            try {
                json j = json::parse(msg);

                json response;
                response["path"] = "relocate_pose";
                response["code"] = "00";
                json data;
                data["cid"] = get_sn();
                data["mapId"] = get_map_id();
                response["data"] = data;
                send(response.dump());

                if (j.contains("pose"))
                {
                    auto pose = j["pose"];

                    double px = pose["position"]["x"];
                    double py = pose["position"]["y"];
                    double pz = pose["position"]["z"];

                    double ox = pose["orientation"]["x"];
                    double oy = pose["orientation"]["y"];
                    double oz = pose["orientation"]["z"];
                    double ow = pose["orientation"]["w"];

                    RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Pose Position: [%.3f, %.3f, %.3f]", px, py, pz);
                    RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Pose Orientation: [%.3f, %.3f, %.3f, %.3f]", ox, oy, oz, ow);

                    geometry_msgs::msg::PoseStamped goal;
                    goal.header.frame_id = "map";
                    goal.header.stamp = node_->get_clock()->now();  

                    goal.pose.position.x = px;
                    goal.pose.position.y = py;
                    goal.pose.position.z = pz;
                    goal.pose.orientation.x = ox;
                    goal.pose.orientation.y = oy;
                    goal.pose.orientation.z = oz;
                    goal.pose.orientation.w = ow;
                    //这里应该替换为我的发布定位的函数
                    sendRelocationRequest(toPoseWithCov(goal));
                    RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Goal ready, not sending yet.");
                    
                }
            } 
            catch (const std::exception& e)
            {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
            }
        };

//#pragma endregion

//#pragma region //导航
    msgHandlers["multi_goal"] = [this](const std::string& msg) {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        try {
            json j = json::parse(msg);

            json response;
            response["path"] = "multi_goal";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            if (j.contains("mapId")) {
                set_map_id(j["mapId"]);
            }
            data["mapId"] = get_map_id();

            if (j.contains("planId")) {
                set_plan_id(j["planId"]);
            }
            data["planId"] = get_plan_id();

            response["data"] = data;
            std::cout<<response.dump()<<std::endl;
            send(response.dump());
            if(is_node_running(nav2_node))
            {
                std::cout<<"导航节点正在运行"<<std::endl;
            }
            else
            {
                 startNav();
            } 
            // node_start(PKG_TYPE_NAVIGATION);
            // startNav();
            target_points_.clear();
            std::cout << "\n目标点列表：" << std::endl;
            for (size_t i = 0; i < j["targetPoints"].size(); ++i) 
            {
                if(i==0)
                {
                    Return_Flight.pose.header.frame_id = "map";
                    Return_Flight.pose.header.stamp = node_->get_clock()->now();
                    auto &target = j["targetPoints"][i];
                    Return_Flight.pose.pose.position.x = target["position"]["x"];
                    Return_Flight.pose.pose.position.y = target["position"]["y"];
                    Return_Flight.pose.pose.position.z = target["position"]["z"];
                    Return_Flight.pose.pose.orientation.x = target["orientation"]["x"];
                    Return_Flight.pose.pose.orientation.y = target["orientation"]["y"];
                    Return_Flight.pose.pose.orientation.z = target["orientation"]["z"];
                    Return_Flight.pose.pose.orientation.w = target["orientation"]["w"];
                }
                TargetPoint tp;

                auto& target = j["targetPoints"][i];
                
                // 读取位置信息
                double x = target["position"]["x"];
                double y = target["position"]["y"];
                double z = target["position"]["z"];
                tp.x = x;
                tp.y = y;
                tp.z = z;
                
                // 读取朝向信息
                double w = target["orientation"]["w"];
                double ox = target["orientation"]["x"];
                double oy = target["orientation"]["y"];
                double oz = target["orientation"]["z"];

                tp.orientation.x = ox;
                tp.orientation.y = oy;
                tp.orientation.z = oz;
                tp.orientation.w = w;
                
                // 读取超时时间
                int timeout = target["timeout"];

                tp.timeout = timeout;

                // 输出
                std::cout << "目标点 " << i+1 << "：" << std::endl;
                std::cout << "  位置：(" << tp.x << ", " << tp.y << ", " << tp.z << ")" << std::endl;
                std::cout << "  朝向：(" << tp.orientation.w << ", " << tp.orientation.x << ", " << tp.orientation.y << ", " << tp.orientation.z << ")" << std::endl;
                std::cout << "  超时时间：" << tp.timeout << "秒" << std::endl;

                target_points_.push_back(tp);
            }
            saveJsonTargetPoint(g_navigation_filename);
        } 
        catch (const std::exception& e) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

    msgHandlers["navigation_start"] = [this](const std::string& msg) {
        handleNavigationCommand(msg, "navigation_start");
    };

    msgHandlers["navigation_stop"] = [this](const std::string& msg) {
        handleNavigationCommand(msg, "navigation_stop");
    };

//#pragma endregion

//#pragma region //地图管理
    msgHandlers["set_current_map"] = [this](const std::string& msg) 
    {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try 
        {
            json j = json::parse(msg);

            if (j.contains("mapId")) 
            {
                set_map_id(j["mapId"]);
            }

            // 提取字段
            response["path"] = "set_current_map";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            data["mapId"] = get_map_id();
            response["data"] = data;
            send(response.dump());
            //设置导航地图停止建图算法和导航算法
            stopMapping();
            
            stopNav();
            // node_stop(PKG_TYPE_BASE);
            //web_ws/src/web/maps + sn + mapid
            std::string local_maps_path = LOCAL_MAPS_DIR + "/" + get_sn() + "/" + get_map_id();
            if (!fs::exists(local_maps_path))
            {
                fs::create_directories(local_maps_path);
            }
            else
            {
                if (fs::exists(local_maps_path) && fs::is_directory(local_maps_path)) 
                {
                    for (const auto& entry : fs::directory_iterator(local_maps_path)) 
                    {
                        fs::remove_all(entry.path()); // 删除文件或文件夹
                    }
                    std::cout << "目录已清空: " << local_maps_path << std::endl;
                } else 
                {
                    std::cout << "目录不存在: " << local_maps_path << std::endl;
                }
            }

            // if (j.contains("pcdUrl")) 
            // {
            //     //TODO 下载url_pcd
            //     std::string url_pcd = j["pcdUrl"].get<std::string>();
            //     RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pcdUrl: %s", url_pcd.c_str());
            //     std::string output_file = local_maps_path + "/cloud_map.pcd";
            //     file_download(url_pcd, output_file);
            // }
            // if (j.contains("txtUrl")) 
            // {
            //     //TODO 下载url_txt
            //     std::string url_txt = j["txtUrl"].get<std::string>();
            //     RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "txtUrl: %s", url_txt.c_str());
            //     std::string output_file = local_maps_path + "/pose.txt";
            //     file_download(url_txt, output_file);
            // }
            if (j.contains("pgmUrl")) 
            {
                //TODO 下载url_pgm
                std::string url_pgm = j["pgmUrl"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pgmUrl: %s", url_pgm.c_str());
                std::string output_file = local_maps_path + "/map.pgm";
                file_download(url_pgm, output_file);
            }
            if (j.contains("yamlUrl")) 
            {
                //TODO 下载url_yaml
                std::string url_yaml = j["yamlUrl"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "yamlUrl: %s", url_yaml.c_str());
                std::string output_file = local_maps_path + "/map.yaml";
                file_download(url_yaml, output_file);
            }
            // if (j.contains("pathUrl")) 
            // {
            //     //TODO 下载url_path
            //     std::string url_path = j["pathUrl"].get<std::string>();
            //     RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pathUrl: %s", url_path.c_str());
            //     std::string output_file = local_maps_path + "/path.txt";
            //     file_download(url_path, output_file);
            // }
            MapManager::getInstance().setCurrentMap(get_sn(), get_map_id());
            MapManager::getInstance().copyPgmFile(local_maps_path, ALG_PGM_DIR);
            // MapManager::getInstance().copyPcdFile(local_maps_path, ALG_PCD_MAPPING_DIR);
            // MapManager::getInstance().copyPcdFile(local_maps_path, ALG_PCD_LOCALIZATION_DIR);
            //启动定位和导航节点
            //等待地图文件准备好
            startNav();
            // node_start(PKG_TYPE_LOCALIZATION);
            // node_start(PKG_TYPE_NAVIGATION);
            
        } 
        catch (const std::exception& e) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

    msgHandlers["get_current_map"] = [this](const std::string& msg) {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);

            // 基本信息
            response["path"]     = "get_current_map";
            response["code"] = "00";
            json data;
            data["cid"]       = get_sn();
            data["mapId"]  = get_map_id();

            // 基础目录
            std::string local_maps_path = LOCAL_MAPS_DIR + "/" + get_sn() + "/" + get_map_id();

            // 依次处理需要上传的文件
            data["pcdUrl"]  = upload_file_and_get_url(local_maps_path + "/scans.pcd");
            data["txtUrl"]  = upload_file_and_get_url(local_maps_path + "/pose.txt");
            data["pgmUrl"]  = upload_file_and_get_url(local_maps_path + "/map.pgm");
            data["yamlUrl"] = upload_file_and_get_url(local_maps_path + "/map.yaml");

            // path.txt 需要先判断是否存在
            fs::path path_file = local_maps_path + "/path.txt";
            if (fs::exists(path_file) && fs::is_regular_file(path_file)) 
            {
                data["pathUrl"] = upload_file_and_get_url(path_file.string());
            }
            response["data"]     = data;
            // 发送结果
            send(response.dump());
        } 
        catch (const std::exception& e) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

    msgHandlers["edit_current_map"] = [this](const std::string& msg) {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);

            // 提取字段
            response["path"] = "edit_current_map";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            data["mapId"] = get_map_id();
            response["data"] = data;
            send(response.dump());
            if (j.contains("pgmUrl")) {
                //TODO 下载url_pgm 更新
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pgmUrl: %s", j["pgmUrl"].get<std::string>().c_str());
                std::string url_pgm = j["pgmUrl"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "pgmUrl: %s", url_pgm.c_str());
                std::string local_maps_path = LOCAL_MAPS_DIR + "/" + get_sn() + "/" + get_map_id();
                std::string output_file = local_maps_path + "/map.pgm";
                fs::path filePath = local_maps_path + "/map.pgm";
                if (fs::exists(filePath) && fs::is_regular_file(filePath)) {
                    try {
                        fs::remove(filePath);
                        std::cout << "文件已删除: " << filePath << std::endl;
                    } catch (const fs::filesystem_error& e) {
                        std::cerr << "删除失败: " << e.what() << std::endl;
                    }
                } 
                file_download(url_pgm, output_file);
                //node_stop_nav(PKG_TYPE_NAVIGATION);
                //更新地图后重新启动导航节点
                stopNav();
                MapManager::getInstance().copyPgmFile(local_maps_path, ALG_PGM_DIR);
                
            }

            if (j.contains("yamlUrl")) {
                //TODO yamlUrl 更新
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "yamlUrl: %s", j["yamlUrl"].get<std::string>().c_str());
                std::string url_pgm = j["yamlUrl"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "yamlUrl: %s", url_pgm.c_str());
                std::string local_maps_path = LOCAL_MAPS_DIR + "/" + get_sn() + "/" + get_map_id();
                std::string output_file = local_maps_path + "/map.yaml";
                fs::path filePath = local_maps_path + "/map.yaml";
                if (fs::exists(filePath) && fs::is_regular_file(filePath)) {
                    try {
                        fs::remove(filePath);
                        std::cout << "文件已删除: " << filePath << std::endl;
                    } catch (const fs::filesystem_error& e) {
                        std::cerr << "删除失败: " << e.what() << std::endl;
                    }
                } 
                file_download(url_pgm, output_file);
                // node_stop_nav(PKG_TYPE_NAVIGATION);
                MapManager::getInstance().copyPgmFile(local_maps_path, ALG_PGM_DIR);
            }
            //node_start(PKG_TYPE_NAVIGATION);
            startNav();
        } catch (const std::exception& e) {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

//#pragma endregion

//#pragma region //业务接口
    //NRTK账号设置接口
    msgHandlers["set_nrtk"] = [this](const std::string& msg) {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);

            // 提取字段
            response["path"] = "set_nrtk";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            response["data"] = data;
            send(response.dump());

            if (j.contains("serverIp")) {
                nRTKConfig.server_ip = j["serverIp"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "serverIp: %s", nRTKConfig.server_ip.c_str());
                
            }
            if (j.contains("port")) {
                nRTKConfig.port = j["port"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "port: %s", nRTKConfig.port.c_str());
            }
            if (j.contains("mountPoint")) {
                nRTKConfig.mount_point = j["mount_point"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "mount_point: %s", nRTKConfig.mount_point.c_str());
            }
            if (j.contains("username")) {
                nRTKConfig.username = j["username"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "username: %s", nRTKConfig.username.c_str());
            }
            if (j.contains("password")) {
                nRTKConfig.password = j["password"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "password: %s", nRTKConfig.password.c_str());
            }

            //publish  发布话题

        } catch (const std::exception& e) {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

    //NRTK账号查询接口
    msgHandlers["get_nrtk"] = [this](const std::string& msg) {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);

            // 提取字段
            response["path"] = "get_nrtk";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            data["serverIp"] = nRTKConfig.server_ip;
            data["port"] = nRTKConfig.port;
            data["mountPoint"] = nRTKConfig.mount_point;
            data["username"] = nRTKConfig.username;
            data["password"] = nRTKConfig.password;
            response["data"] = data;
            send(response.dump());

        } catch (const std::exception& e) {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

    //设置最大导航速度
    msgHandlers["set_max_speed"] = [this](const std::string& msg) {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);

            // 提取字段
            response["type"] = "set_max_speed";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            response["data"] = data;
            send(response.dump());

            if (j.contains("maxSpeed")) 
            {
                double max_speed = j["maxSpeed"].get<double>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "maxSpeed: %f", max_speed);
            }
            

        } catch (const std::exception& e) {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

//#pragma endregion

    //机器人模式切换
    msgHandlers["set_robot_mode"] = [this](const std::string& msg) 
    {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        std::cout << msg << std::endl;
        json response; //构建上行报文

        try {
            json j = json::parse(msg);

            // 提取字段
            response["path"] = "set_robot_mode";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            //这里会拿到一个mode String
            //status 
            data["mode"] = j["mode"].get<std::string>();
            response["data"] = data;
            //做判断是否成功_
            send(response.dump());

            std::string mode = "";
            //如果下行报文存在mode字段
            if (j.contains("mode")) 
            {
                //获取当前的状态 获取当前mode
                
                mode = j["mode"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "mode: %s", mode.c_str());
                //转化为enum
                current_mode = stringToMode(mode); 
                //切换手动
                if(current_mode == MANUAL)
                {
                    manual_cmd_vel_twist.linear.x = 0;
                    manual_cmd_vel_twist.linear.y = 0;
                    manual_cmd_vel_twist.angular.z = 0;
                    publish_manual_cmd_vel(manual_cmd_vel_twist);
                }
                // 创建消息 为1切换到手动模式
                std_msgs::msg::Int32 msg;
                msg.data = 1;   // 假设 mode 是 std::string 类型
                //发布消息切换模式
                mode_pub->publish(msg);
            }
        } 
        catch (const std::exception& e) 
        {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };

    //机器人手动控制
    msgHandlers["manual_control"] = [this](const std::string& msg)
    {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;

        try {
            json j = json::parse(msg);

            // 提取字段
            response["path"] = "manual_control";
            response["code"] = "00";
            json data;
            data["cid"] = get_sn();
            data["action"] = j["action"].get<std::string>();
            response["data"] = data;

            send(response.dump());
            std::cout<<"应答为"<<response.dump()<<std::endl;
            std::string action = "";
            double speed = 0;

            if (j.contains("action")) {
                action = j["action"].get<std::string>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "action: %s", action.c_str());

                if(action == "stop"){
                    manual_cmd_vel_twist.linear.x = 0;
                    manual_cmd_vel_twist.linear.y = 0;
                    manual_cmd_vel_twist.angular.z = 0;
                    publish_manual_cmd_vel(manual_cmd_vel_twist);
                }
            }
            if (j.contains("speed")) {
                speed = j["speed"].get<double>();
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "speed: %f", speed);

                if(!action.empty()){
                    if(action == "move_forward") 
                    {
                        manual_cmd_vel_twist.linear.x = speed;
                        manual_cmd_vel_twist.linear.y = 0;
                        manual_cmd_vel_twist.angular.z = 0;
                    } 
                    else if(action == "move_backward") 
                    {
                        manual_cmd_vel_twist.linear.x = -speed;
                        manual_cmd_vel_twist.linear.y = 0;
                        manual_cmd_vel_twist.angular.z = 0;
                    } else if(action == "turn_left") {
                        manual_cmd_vel_twist.linear.x = 0;
                        manual_cmd_vel_twist.linear.y = 0;
                        manual_cmd_vel_twist.angular.z = -speed;
                    } else if(action == "turn_right") {
                        manual_cmd_vel_twist.linear.x = 0;
                        manual_cmd_vel_twist.linear.y = 0;
                        manual_cmd_vel_twist.angular.z = speed;
                    } 
                    //        api_map["STANDDOWN"] = 1005;
                    //     api_map["BALANCESTAND"] = 1002;
                    else if(action == "stand_up")//站立 1002
                    {
                        //站立之后 要切换姿态
                        request.header.identity.api_id = api_map["BALANCESTAND"];
                        api_pub->publish(request);
                        //等待3s
                        std::this_thread::sleep_for(std::chrono::seconds(5));
                        publishWirelessController();
                    }
                    else if(action == "stand_down")//蹲下
                    {
                        request.header.identity.api_id = api_map["STANDDOWN"];
                        api_pub->publish(request);
                    }
                    else {
                        manual_cmd_vel_twist.linear.x = 0;
                        manual_cmd_vel_twist.linear.y = 0;
                        manual_cmd_vel_twist.angular.z = 0;
                    }
                    publish_manual_cmd_vel(manual_cmd_vel_twist);
                }
            }
        } catch (const std::exception& e) {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "JSON parse error: %s", e.what());
        }
    };
    msgHandlers["navigation_pause"] = [this](const std::string& msg)
    {
        //机器人急停,切换姿态,切换到平衡站立的状态即可
        //打印下行报文
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        nav_Status = "pause";
        //发送上行报文
        json response;
        response["path"] = "navigation_pause";
        response["code"] = "00";
        json data;
        data["cid"] = get_sn();
        data["taskId"] = get_task_id();
        response["data"] = data;
        request.header.identity.api_id = 1004;//站立
        api_pub->publish(request);
        send(response.dump());
    };
    msgHandlers["navigation_continue"] = [this](const std::string& msg)
    {
        //机器人继续,切换姿态,切换到踏步前进的状态即可
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json response;
        response["path"] = "navigation_continue";
        response["code"] = "00";
        json data;
        data["cid"] = get_sn();
        data["taskId"] = get_task_id();
        response["data"] = data;
        // request.header.identity.api_id = api_map["BALANCESTAND"];
        // api_pub->publish(request);
        // //等待3s
        // std::this_thread::sleep_for(std::chrono::seconds(5));
        send(response.dump());
        publishWirelessController();
        nav_Status = "runing";
    };
        //一键回充
    msgHandlers["robot_recharge"] = [this](const std::string& msg)
    {
        //打印消息
        json response;
        response["path"] = "robot_recharge";
        response["code"] = "00";
        response["cid"] = get_sn();
        send(response.dump());
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "%s", msg.c_str());
        json j = json::parse(msg);
        Charging_pile.pose.header.frame_id = "map";
        Charging_pile.pose.header.stamp = node_->get_clock()->now();
        Charging_pile.pose.pose.position.x = j["targetPoint"]["x"];
        Charging_pile.pose.pose.position.y = j["targetPoint"]["y"];
        Charging_pile.pose.pose.position.z = j["targetPoint"]["z"];
        Charging_pile.pose.pose.orientation.x = j["targetPoint"]["orientation"]["x"];
        Charging_pile.pose.pose.orientation.y = j["targetPoint"]["orientation"]["y"];
        Charging_pile.pose.pose.orientation.z = j["targetPoint"]["orientation"]["z"];
        Charging_pile.pose.pose.orientation.w = j["targetPoint"]["orientation"]["w"];
        //发布充电点
        //goal.pose.header.frame_id = "map";
        goal_handle_future_ = goal_client_->async_send_goal(Charging_pile, goal_options_);
    };
    msgHandlers["one_click_return_navigation"] = [this](const std::string& msg)
    {
        //定义回复的上行报文
        json Response;
        Response["path"] = "one_click_return_navigation";
        Response["code"] = "00";
        json data;
        data["cid"] = get_sn();
        Response["data"] = data;
        send(Response.dump());
        goal_client_->async_send_goal(Return_Flight, goal_options_);
    };
  }
};

#endif
