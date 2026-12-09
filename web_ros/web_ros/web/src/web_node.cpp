#include <rclcpp/rclcpp.hpp>
#include "tcpsocket_client.h"
#include "ultrasonic_tcp_client.h"
#include "map_server.h"
#include "file_update.h"
#include "file_download.h"
#include <nlohmann/json.hpp>
#include <iostream>
#include <string>
#include <yaml-cpp/yaml.h>
#include "common.h"

using json = nlohmann::json; // 简化命名

struct WebNodeConfig {
    std::string url;
    int port;
    std::string sn;
    std::string area_id;
};

WebNodeConfig loadWebNodeConfig(const std::string& yaml_file) {
    WebNodeConfig config;
    YAML::Node root = YAML::LoadFile(yaml_file);

    if (root["web_node"]) {
        auto node = root["web_node"];
        config.url = node["url"].as<std::string>();
        config.port = node["port"].as<int>();
        config.sn = node["sn"].as<std::string>();
        config.area_id = node["area_id"].as<std::string>();
    } else {
        throw std::runtime_error("Missing 'web_node' section in YAML file");
    }
    return config;
}

static int nvFlag = 0;
int main(int argc, char** argv) {
    // 初始化 ROS 2
    rclcpp::init(argc, argv);

    auto node = rclcpp::Node::make_shared("web_node");

    WebNodeConfig cfg = loadWebNodeConfig(params_yaml_path);

    std::cout << "URL: " << cfg.url << std::endl;
    std::cout << "Port: " << cfg.port << std::endl;
    std::cout << "SN: " << cfg.sn << std::endl;
    std::cout << "Area ID: " << cfg.area_id << std::endl;

    cfg.url = cfg.url + cfg.sn;
    RCLCPP_INFO(node->get_logger(), "ws = %s", cfg.url.c_str());

    //加载地图管理
    MapManager::getInstance().set_path(LOCAL_MAPS_DIR);
    if (MapManager::getInstance().loadManagerInfo()) {
        RCLCPP_INFO(node->get_logger(), "Map get currentloadManagerInfo ok");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "Map get currentloadManagerInfo failed");
    }
    std::string current_serial_number;
    std::string current_map_id;
    if (MapManager::getInstance().getCurrentMap(current_serial_number, current_map_id)) {
        RCLCPP_INFO(node->get_logger(), "Map get current map ok current_serial_number=%s current_map_id=%s", current_serial_number.c_str(), current_map_id.c_str());
        TcpSocketClientSingleton::getInstance().set_map_id(current_map_id);
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "Map get current map failed");
    }

    // 初始化 TcpSocket 客户端
    TcpSocketClientSingleton::getInstance().set_node(node);
    TcpSocketClientSingleton::getInstance().set_sn(cfg.sn);
    TcpSocketClientSingleton::getInstance().set_area_id(cfg.area_id);

    UltraSonicTcpClient::getInstance().set_node(node);

    TcpSocketClientSingleton::getInstance().init();
    TcpSocketClientSingleton::getInstance().start();

    //UltraSonicTcpClient::getInstance().init();
    //UltraSonicTcpClient::getInstance().start();

    rclcpp::WallRate loop_rate(10);  

    try {
        while (rclcpp::ok()) {
            try {
                TcpSocketClientSingleton::getInstance().navTimeoutCallback();
                int cnt = TcpSocketClientSingleton::getInstance().add_get_heart_cnt();
                if(cnt %50 == 0){
                    TcpSocketClientSingleton::getInstance().createRobotStatus(0, 0);
                    TcpSocketClientSingleton::getInstance().clear_heart_cnt();

                    // if(nvFlag == 0){
                    //     nvFlag = 1;
                    //     TcpSocketClientSingleton::getInstance().startNav();
                    // }

                    // sleep(15);

                    // if(nvFlag == 1){
                    //     nvFlag = 2;
                    //     TcpSocketClientSingleton::getInstance().stopNav();
                    // }
                }

                rclcpp::spin_some(node);
                loop_rate.sleep();
            } catch (const std::exception& e) {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Error in main loop: %s", e.what());
            }
        }
    } catch (const std::exception& e) {
        RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "Fatal error: %s", e.what());
    }

    // 退出
    rclcpp::shutdown();
    return 0;
}

