#ifndef ULTRASONIC_TCP_CLIENT_H
#define ULTRASONIC_TCP_CLIENT_H

#include <iostream>
#include <functional>
#include <string>
#include <unordered_map>
#include <nlohmann/json.hpp>
#include "hv/TcpClient.h"
#include "yaml-cpp/yaml.h"
#include <rclcpp/rclcpp.hpp>
#include <filesystem>
#include <thread>
#include <mutex>
#include "std_msgs/msg/string.hpp"
#include "common.h"
#include "device_identifier.h"

namespace fs = std::filesystem;

using json = nlohmann::json;
using namespace hv;

class UltraSonicTcpClient {
public:
    static UltraSonicTcpClient& getInstance() {
        static UltraSonicTcpClient instance;
        return instance;
    }

    void init() {
        tcpConfig = loadTcpConfig(ultrasonic_tcp_yaml_path);

        std::cout << "ultrasonic tcp ip: " << tcpConfig.ip << std::endl;
        std::cout << "ultrasonic tcp port: " << tcpConfig.port << std::endl;

        client_.onConnection = [this](const SocketChannelPtr& conn) {
            std::string peeraddr = conn->peeraddr();
            if (conn->isConnected()) {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "ultrasonic Connected successfully %s connfd=%d", peeraddr.c_str(), conn->fd());
            } else {
                RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "ultrasonic disconnected to %s connfd=%d", peeraddr.c_str(), conn->fd());
            }
        };

        client_.onMessage = [&](const SocketChannelPtr& conn, Buffer* buf) {
            std::string msg((char*)buf->data(), (int)buf->size());
            try {
                spdlog::info("ultrasonic tcp server rcv msg: {}", msg);
                publish_ultrasonic(msg);

                // //上传数据格式 
                // {
                //     "path"      : "/sensor/ultrasonic/update",
                //     "time"      : "xxx",
                //     "realtimeDistance"  : 100, //mm
                //     "processedDistance"  : 100, //mm
                //     "temperature"  : 10
                // }
                // json j = json::parse(msg);
                // int realtimeDistance = -3;
                // int processedDistance = -3;
                // float temperature = 0;
                // if(j.contains("realtimeDistance")){
                //     realtimeDistance = j["realtimeDistance"];
                // }
                // if(j.contains("processedDistance")){
                //     processedDistance = j["processedDistance"];
                // }
                // if(j.contains("temperature")){
                //     temperature = j["temperature"];
                // }
                // if((realtimeDistance < 0) || (processedDistance < 0)){
                //     //没障碍
                // } else {
                //     //有障碍
                // }
                
            } catch (const std::exception& e) {
                RCLCPP_ERROR(rclcpp::get_logger(NODE_NAME), "ultrasonic Failed to parse message: %s", e.what());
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
    }

    void start() {
        tcpConfig = loadTcpConfig(ultrasonic_tcp_yaml_path);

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

    void stop() {
        client_.setReconnect(NULL);
        client_.closesocket();
    }


    void send(const std::string& msg) {
        if (client_.isConnected()) {
            client_.send(msg);
        } else {
            RCLCPP_INFO(rclcpp::get_logger(NODE_NAME), "ultrasonic [TcpSocketClient] Cannot send: Not connected!");
        }
    }
  
    void set_node(rclcpp::Node::SharedPtr n) {
        node_ = n;
        ultrasonic_pub = node_->create_publisher<std_msgs::msg::String>("/ultrasonic", 10); 
    }

    rclcpp::Node::SharedPtr get_node() const {
        return node_;
    }

private:
    
    TcpClient client_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ultrasonic_pub;  
   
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

    UltraSonicTcpClient() = default;
    ~UltraSonicTcpClient() = default;
    UltraSonicTcpClient(const UltraSonicTcpClient&) = delete;
    UltraSonicTcpClient& operator=(const UltraSonicTcpClient&) = delete;

    void publish_ultrasonic(const std::string& data) {
        std_msgs::msg::String msg;
        msg.data = data;
        if (ultrasonic_pub) {
            ultrasonic_pub->publish(msg);
        } else {
            RCLCPP_WARN(node_->get_logger(), "Publisher not initialized!");
        }
    }
};

#endif
