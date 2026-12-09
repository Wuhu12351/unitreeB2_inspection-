#ifndef COMMON_H
#define COMMON_H

#include <string>

#define NODE_NAME "web"

#define XG_CHANXUECHE 0

#define HELLO_DOG       1

//配置参数目录
//pgk_yaml_path 为什么也是一个yaml文件 文件内容是什么
const std::string PKG_YAML_PATH = "/home/unitree/web_ws/src/web/config/pkg.yaml";
const std::string config_yaml_path = "//home/unitree/web_ws/src/web/config/config.yaml";
const std::string params_yaml_path = "/home/unitree/web_ws/src/web/config/params.yaml";
const std::string tcp_yaml_path = "/home/unitree/web_ws/src/web/config/tcp.yaml";

const std::string ultrasonic_tcp_yaml_path = "/home/unitree/web_ws/src/web/config/ultrasonic_tcp.yaml";

//用来存储导航点的文件
const std::string g_navigation_filename = "/home/unitree/web_ws/navigation_task.json";

const std::string LOCAL_MAPS_DIR = "/home/unitree/web_ws/src/web/maps";

const std::string ALG_PGM_DIR = "/home/unitree/UNITREE_B2_WS/install/nav2/share/nav2/map";
const std::string ALG_PCD_MAPPING_DIR = "/home/unitree/yln_3Dslam/src/FAST_LIO-ROS2/PCD";
const std::string ALG_PCD_LOCALIZATION_DIR = "/home/unitree/app/na_localization_lslidar/src/na_localization/PCD";

const std::string URL_FILE_DOWNLOAD = "https://wh.eleno.cn:20007/fs/download?path=";
const std::string URL_FILE_UPLOAD = "https://wh.eleno.cn:20007/fs/upload";
//robot_status
const std::string robot_txt_paht = "/home/unitree/web_ws/src/web/database/robot_error.txt";

#endif
