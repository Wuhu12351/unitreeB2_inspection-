#ifndef FAULT_MANAGER_H_
#define FAULT_MANAGER_H_
#include "iostream"
#include <map>
#include <vector>
#include <mutex>
#include <string>
#include <chrono>
#include "boost/uuid/uuid.hpp" //uuid类
#include "boost/uuid/uuid_generators.hpp" //生成器
#include "boost/uuid/uuid_io.hpp" //流操作
#include "robot_status.h"
#include "atomic"
#include "cstdint"
#include <algorithm>
#include "fault_persistence.h"
//错误管理类
class FaultManager
{
public:
  FaultManager()
  {
    //从文件中加载文件
    auto records = persistence_.load();
    for (const auto& r : records)
    {
        RobotFault f;
        f.faultId = r.faultId;
        f.faultCode = r.faultCode;
        f.faultName = faultCodeToName.at(r.faultCode);
        f.level = faultCodeToLevel.at(r.faultCode);
        f.module = faultCodeToModule.at(r.faultCode);
        f.relatedField = faultCodeToField.at(r.faultCode);
        f.state = FaultState::ACTIVE;
        f.first_ts = r.first_ts;
        f.last_ts  = r.first_ts;

        active_faults_.emplace(r.faultCode, f);
    }
  }
  // 触发一个故障
  void raiseFault(const std::string& faultCode)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    //如果当前的错误已经存在活跃的错误列表中
    auto it = active_faults_.find(faultCode);
    if(it!=active_faults_.end())
    {
      it->second.last_ts = now();
      it->second.state = FaultState::ACTIVE;
      return ;
    }
    //如果是新故障
    RobotFault new_fault;
    new_fault.faultId = generateFaultUUID();
    new_fault.faultCode = faultCode;
    new_fault.faultName = faultCodeToName.at(faultCode);
    //组织new_fault的其他字段
    new_fault.level = faultCodeToLevel.at(faultCode);
    new_fault.module = faultCodeToModule.at(faultCode);
    new_fault.relatedField = faultCodeToField.at(faultCode);
    new_fault.state = FaultState::ACTIVE;
    new_fault.first_ts = now();
    new_fault.last_ts = new_fault.first_ts;
    active_faults_.emplace(faultCode,new_fault);
    //记录故障发生的时间
    pending_events_.push_back(
      {
        FaultState::ACTIVE,
        new_fault,
        now()
      }
    );
    //添加到持久化文件中去
    persistence_.append({
    new_fault.faultCode,
    new_fault.faultId,
    new_fault.first_ts
    });
  }

  // 清除一个故障
  void clearFault(const std::string& faultCode)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = active_faults_.find(faultCode);
    if(it == active_faults_.end())
    {
      return; //当前错误码不存在列表中
    }
    RobotFault fault = it->second;
    active_faults_.erase(it);
    pending_events_.push_back(
      {
        FaultState::CLEARED,
        fault,
        now()
      }
    );
    persistence_.removeById(fault.faultId);
  }
  //调用一次该函数，获取并清空当前的故障事件队列
  std::vector<FaultEvent> consumeFaultEvents()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<FaultEvent> events;
    events.swap(pending_events_); // 原子性清空
    return events;
  }
  // 获取当前所有“活跃故障”
  std::vector<RobotFault> getActiveFaults() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<RobotFault> faults;
    for (const auto& it:active_faults_)
    {
      faults.push_back(it.second);
    }
    return faults;
  }

  // 获取系统最高故障等级
  FaultLevel getGlobalFaultLevel() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    FaultLevel max_levle = FaultLevel::Slight;
    for(const auto& it:active_faults_)
    {
      if(static_cast<int>(it.second.level) > static_cast<int>(max_levle))
      {
        max_levle = it.second.level;
      }
    }
    return max_levle;
  }
  std::string generateFaultUUID()
  {
    boost::uuids::uuid uuid = generator();
    std::string s = boost::uuids::to_string(uuid);
    s.erase(std::remove(s.begin(), s.end(), '-'), s.end());
    return s;
  }
private:
  // 获取当前时间戳（毫秒）
  uint64_t now() const
  {
    return std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  mutable std::mutex mutex_;
  //当前正活跃的错误列表 
  std::map<std::string, RobotFault> active_faults_;
  // inline static std::atomic<uint16_t> seq{0};
  //存储事件队列
  std::vector<FaultEvent> pending_events_;
  boost::uuids::random_generator generator;
  FaultPersistence persistence_{"/home/unitree/web_ws/src/web/database/robot_error.txt"};
};

#endif  // FAULT_MANAGER_H_
