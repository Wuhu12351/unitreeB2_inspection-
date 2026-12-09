#ifndef FILE_UPDATE_H
#define FILE_UPDATE_H

#include <sys/socket.h>
#include <sys/un.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include <iostream>
#include <thread>
#include <atomic>
#include <mutex>
#include <nlohmann/json.hpp>
#include "hv/requests.h"
#include <string>
#include <rclcpp/rclcpp.hpp>
#include "common.h"

std::string file_upload(const std::string& url, const std::string& path) {
    // RCLCPP_INFO(rclcpp::get_logger("upload"), "Uploading file to url -> %s path-> %s", url.c_str(), path.c_str()) ;
    std::string fileUpdateHttpUrlFinal = url;
    auto resp = requests::uploadFormFile(
        fileUpdateHttpUrlFinal.c_str(),
        "file",
        path.c_str()
    );

    if (resp == nullptr || resp->status_code != 200) {
        RCLCPP_INFO(rclcpp::get_logger("upload"), "uploadFormFile failed!") ;
        return "";
    }

    std::cout << resp->status_code << " " << resp->status_message() << "\n";
    std::cout << resp->body << std::endl;

    try {
        nlohmann::json jsonData = nlohmann::json::parse(resp->body);
        if (jsonData.contains("data") && jsonData["data"].is_object()) {
            std::string dataStr = jsonData["data"].dump();
             return dataStr;
        }
        else return "";
    } catch (const std::exception& e) {
        std::cerr << "Failed to parse upload response: " << e.what() << std::endl;
        return "";
    }
}

std::string yln_file_upload(const std::string& url, const std::string& path) {
    // RCLCPP_INFO(rclcpp::get_logger("upload"), "Uploading file to url -> %s path-> %s", url.c_str(), path.c_str()) ;
    std::string fileUpdateHttpUrlFinal = url;
    auto resp = requests::uploadFormFile(
        fileUpdateHttpUrlFinal.c_str(),
        "file",
        path.c_str()
    );

    if (resp == nullptr || resp->status_code != 200) {
        RCLCPP_INFO(rclcpp::get_logger("upload"), "uploadFormFile failed!") ;
        return "";
    }

    std::cout << resp->status_code << " " << resp->status_message() << "\n";
    std::cout << resp->body << std::endl;

    try {
        nlohmann::json jsonData = nlohmann::json::parse(resp->body);
        return jsonData["data"].get<std::string>();
    } catch (const std::exception& e) {
        std::cerr << "Failed to parse upload response: " << e.what() << std::endl;
        return "";
    }
}
    

#endif
