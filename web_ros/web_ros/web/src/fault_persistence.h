#ifndef FAULT_PERSISTENCE_H
#define FAULT_PERSISTENCE_H
#include "string.h"
#include "iostream"
#include "mutex"
#include "vector"
#include <fstream>
#include <sstream>
#include <cstdint> 
//错误持久化记录
struct FaultPersistRecord
{
  std::string faultCode;
  std::string faultId;
  uint64_t first_ts;
};
//持久化类
class FaultPersistence
{
public:
  explicit FaultPersistence(const std::string& path)
  : file_path_(path) {}
  //将文件中对应的错误码和错误id转化为vector 用来给fault_manager初始化
  std::vector<FaultPersistRecord> load()
  {
    std::vector<FaultPersistRecord> out;
    std::ifstream in(file_path_);
    if (!in.is_open()) return out;

    std::string line;
    while (std::getline(in, line))
    {
      std::stringstream ss(line);
      FaultPersistRecord r;
      std::getline(ss, r.faultCode, ',');
      std::getline(ss, r.faultId, ',');
      ss >> r.first_ts;
      out.push_back(r);
    }
    return out;
  }
  //往文件里面写入 如果错误被raise了就写入 只在发生的一次加入
  void append(const FaultPersistRecord& r)
  {
    std::lock_guard<std::mutex> lock(file_mutex_);
    std::ofstream out(file_path_, std::ios::app);
    out << r.faultCode << ","
        << r.faultId << ","
        << r.first_ts << "\n";
  }
  //删除对应id的txt文件中的记录
  //核心操作是 创建一个临时文件 将旧的文件内容除了faultid的拷贝到tmp文件下
  //然后再将tmp文件重命令为本来的名称
  void removeById(const std::string& fault_id)
  {
    std::lock_guard<std::mutex> lock(file_mutex_);
    //读取
    std::ifstream in(file_path_);
    //写入
    std::ofstream out(file_path_ + ".tmp");

    std::string line;
    while (std::getline(in, line))
    {
      if (line.find(fault_id) == std::string::npos)
        out << line << "\n";
    }

    in.close();
    out.close();
    std::rename((file_path_ + ".tmp").c_str(), file_path_.c_str());
  }

private:
  std::string file_path_; //文件路径
  std::mutex file_mutex_; //文件互斥锁
};




















#endif 