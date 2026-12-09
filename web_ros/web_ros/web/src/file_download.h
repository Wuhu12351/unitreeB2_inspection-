#ifndef FILE_DOWNLOAD_H
#define FILE_DOWNLOAD_H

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

using namespace hv;

// void file_download(const std::string &url, const std::string &output_file) {
//     auto req = std::make_shared<HttpRequest>();
//     req->method = HTTP_GET;
//     std::string down_url = URL_FILE_DOWNLOAD + url;
//     req->url = down_url; 
//     req->headers["Content-Type"] = "application/json";
//     static HttpClient httpClient;
//     httpClient.sendAsync(req, [req, output_file](const HttpResponsePtr& resp) {
//         if (!resp || resp->status_code != 200) {
//             std::cerr << "Download failed, status = " << (resp ? resp->status_code : -1) << std::endl;
//             return;
//         }

//         const char* ptr_output_file = output_file.c_str();
//         std::ofstream ofs(ptr_output_file, std::ios::binary);
//         if (ofs.is_open()) {
//             ofs.write(resp->body.data(), resp->body.size());
//             ofs.close();
//             std::cout << "File downloaded successfully to " << ptr_output_file << std::endl;
//         } else {
//             std::cerr << "Failed to open output file." << std::endl;
//         }
//     });
// }

// 同步下载文件实现
void file_download(const std::string& url, const std::string& output_path) {
    HttpClient httpClient;
    HttpRequest req;
    HttpResponse resp;

    // 配置请求
    std::string download_url = URL_FILE_DOWNLOAD + url; 
    req.url = download_url.c_str();
    // 可根据需要设置超时时间(毫秒)
    req.timeout = 30000; // 30秒超时

    // 同步发送请求（无回调函数，直接获取响应）
    int ret = httpClient.send(&req, &resp);

    if (ret != 0) {
        // 请求发送失败（网络问题等）
        printf("Download failed: network error, code=%d\n", ret);
        return;
    }

    if (resp.status_code == 200) {
        // 响应成功，写入文件
        std::ofstream ofs(output_path, std::ios::binary);
        if (ofs.is_open()) 
        {
            ofs.write(resp.body.data(), resp.body.size());
            ofs.close();
            printf("File downloaded successfully to: %s\n", output_path.c_str());
        } 
        else 
        {
            printf("Failed to open file for writing: %s\n", output_path.c_str());
        }
    } else {
        // 服务器返回错误状态码
        printf("Download failed: HTTP status code=%d\n", resp.status_code);
    }
}


#endif
