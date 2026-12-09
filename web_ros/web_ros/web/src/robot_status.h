#ifndef ROBOT_STATUS_H 
#define ROBOT_STATUS_H
//这里的作用是定义机器人状态的相关内容
#include <string>
#include <map>
//机器人错误的等级
enum class FaultLevel
{
  Slight = 1,
  Serious = 2,
  Deadly = 3
};
//所属模块出问题
enum class BelongModule
{
  perception,
  mappingLocalization,
  perceptionMappingLocalization,
  fullModule,
  planning,
  underhardWare,
  mappingPlanning
};
//具体错误类型
enum class RelatedStatusField
{
  none,
  lidarFault,
  rtkFault,
  imuFault,
  mappingFault,
  localizationFault,
  relocalizationFault,
  navigationFault,
  soc,
  vol,
  current,
  temp,
  motionTimeout,
  motorOvercurrent,
  batteryCommError,
  jointStartupError,
  mcuCommError,
  motorCommError
};
//错误码对应错误等级表
const std::map<std::string,FaultLevel> faultCodeToLevel = 
{
  {"F001",FaultLevel::Slight},
  {"F002",FaultLevel::Serious},
  {"F003",FaultLevel::Slight},
  {"F004",FaultLevel::Slight},
  {"F005",FaultLevel::Deadly},
  {"F006",FaultLevel::Slight},
  {"F007",FaultLevel::Serious},
  {"F008",FaultLevel::Deadly},
  {"F009",FaultLevel::Serious},
  {"F010",FaultLevel::Serious},
  {"F011",FaultLevel::Serious},
  {"F012",FaultLevel::Serious},
  {"F013",FaultLevel::Serious},
  {"F014",FaultLevel::Serious},
  {"F015",FaultLevel::Serious},
  {"F016",FaultLevel::Deadly},
  {"F017",FaultLevel::Serious},
  {"F018",FaultLevel::Slight},
  {"F019",FaultLevel::Slight},
  {"F020",FaultLevel::Slight},
  {"F021",FaultLevel::Slight},
  {"F022",FaultLevel::Slight},
  {"F023",FaultLevel::Slight},
  {"F024",FaultLevel::Serious},
  {"F025",FaultLevel::Serious},
  {"F026",FaultLevel::Slight},
  {"F027",FaultLevel::Slight},
  {"F028",FaultLevel::Deadly},
  {"F029",FaultLevel::Serious},
  {"F030",FaultLevel::Serious},
  {"F031",FaultLevel::Serious},
  {"F032",FaultLevel::Deadly},
  {"F033",FaultLevel::Serious},
  {"F034",FaultLevel::Deadly},
  {"F035",FaultLevel::Deadly},
  {"F036",FaultLevel::Deadly},
};

//错误码对应的模块问题
const std::map<std::string,BelongModule> faultCodeToModule = 
{
  {"F001",BelongModule::perception},
  {"F002",BelongModule::perception},
  {"F003",BelongModule::mappingLocalization},
  {"F004",BelongModule::mappingLocalization},
  {"F005",BelongModule::perceptionMappingLocalization},
  {"F006",BelongModule::perceptionMappingLocalization},
  {"F007",BelongModule::perceptionMappingLocalization},
  {"F008",BelongModule::fullModule},
  {"F009",BelongModule::mappingLocalization},
  {"F010",BelongModule::mappingLocalization},
  {"F011",BelongModule::mappingLocalization},
  {"F012",BelongModule::mappingLocalization},
  {"F013",BelongModule::mappingLocalization},
  {"F014",BelongModule::mappingLocalization},
  {"F015",BelongModule::mappingPlanning},
  {"F016",BelongModule::fullModule},
  {"F017",BelongModule::planning},
  {"F018",BelongModule::planning},
  {"F019",BelongModule::planning},
  {"F020",BelongModule::planning},
  {"F021",BelongModule::planning},
  {"F022",BelongModule::planning},
  {"F023",BelongModule::planning},
  {"F024",BelongModule::planning},
  {"F025",BelongModule::planning},
  {"F026",BelongModule::underhardWare},
  {"F027",BelongModule::underhardWare},
  {"F028",BelongModule::underhardWare},
  {"F029",BelongModule::underhardWare},
  {"F030",BelongModule::underhardWare},
  {"F031",BelongModule::underhardWare},
  {"F032",BelongModule::underhardWare},
  {"F033",BelongModule::underhardWare},
  {"F034",BelongModule::underhardWare},
  {"F035",BelongModule::underhardWare},
  {"F036",BelongModule::underhardWare},
};
//错误代码对应具体错误类型
const std::map<std::string,RelatedStatusField> faultCodeToField = 
{
  {"F001",RelatedStatusField::none},
  {"F002",RelatedStatusField::lidarFault},
  {"F003",RelatedStatusField::rtkFault},
  {"F004",RelatedStatusField::rtkFault},
  {"F005",RelatedStatusField::lidarFault},
  {"F006",RelatedStatusField::lidarFault},
  {"F007",RelatedStatusField::lidarFault},
  {"F008",RelatedStatusField::imuFault},
  {"F009",RelatedStatusField::mappingFault},
  {"F010",RelatedStatusField::mappingFault},
  {"F011",RelatedStatusField::localizationFault},
  {"F012",RelatedStatusField::localizationFault},
  {"F013",RelatedStatusField::relocalizationFault},
  {"F014",RelatedStatusField::mappingFault},
  {"F015",RelatedStatusField::mappingFault},
  {"F016",RelatedStatusField::none},
  {"F017",RelatedStatusField::navigationFault},
  {"F018",RelatedStatusField::navigationFault},
  {"F019",RelatedStatusField::navigationFault},
  {"F020",RelatedStatusField::navigationFault},
  {"F021",RelatedStatusField::navigationFault},
  {"F022",RelatedStatusField::navigationFault},
  {"F023",RelatedStatusField::navigationFault},
  {"F024",RelatedStatusField::navigationFault},
  {"F025",RelatedStatusField::navigationFault},
  {"F026",RelatedStatusField::soc},
  {"F027",RelatedStatusField::vol},
  {"F028",RelatedStatusField::current},
  {"F029",RelatedStatusField::temp},
  {"F030",RelatedStatusField::imuFault},
  {"F031",RelatedStatusField::motionTimeout},
  {"F032",RelatedStatusField::motorOvercurrent},
  {"F033",RelatedStatusField::batteryCommError},
  {"F034",RelatedStatusField::jointStartupError},
  {"F035",RelatedStatusField::mcuCommError},
  {"F036",RelatedStatusField::motorCommError},
};
//错误代码对应错误名称的映射
const std::map<std::string,std::string> faultCodeToName = 
{
  {"F001","无相机数据"},
  {"F002","障碍物检测失败"},
  {"F003","无GNSS数据"},
  {"F004","RTK非固定解"},
  {"F005","无lidar数据"},
  {"F006","lidar数据丢帧"},
  {"F007","lidar数据丢帧"},
  {"F008","无imu数据"},
  {"F009","建图/定位初始化失败"},
  {"F010","点云地图加载失败"},
  {"F011","定位丢失"},
  {"F012","定位数据异常"},
  {"F013","初始定位时，重定位失败"},
  {"F014","点云地图保存失败"},
  {"F015","栅格地图保存失败"},
  {"F016","系统内存空间不足"},
  {"F017","栅格地图加载失败"},
  {"F018","全局路径规划失败 --起点在障碍物上"},
  {"F019","全局路径规划失败 --起点不在地图上"},
  {"F020","全局路径规划失败 --终点在障碍物上"},
  {"F021","全局路径规划失败 --终点不在地图上"},
  {"F022","全局路径规划失败 --终点不可达"},
  {"F023","局部规划失败"},
  {"F024","局部规划配置参数路径错误"},
  {"F025","超声波传感器故障"},
  {"F026","电池剩余电量过低"},
  {"F027","电池电压异常"},
  {"F028","工作电流过大"},
  {"F029","0号电机高温"},
  {"F030","IMU姿态角异常"},
  {"F031","运动超时故障"},
  {"F032","电机过流故障"},
  {"F033","电池通信故障"},
  {"F034","关节启动故障"},
  {"F035","MCU通信故障"},
  {"F036","电机通信故障"},
};
enum class FaultState
{
  ACTIVE,     // 当前存在
  CLEARED     // 已解除
};
//机器人错误结构体
struct RobotFault
{
  std::string faultCode;
  std::string faultName;
  std::string faultId;
  FaultLevel level;
  BelongModule module;
  RelatedStatusField relatedField;
  FaultState state;
  uint64_t first_ts;
  uint64_t last_ts;
};
struct FaultEvent
{
  FaultState type;
  RobotFault fault;
  uint64_t ts;
};
std::string ModuleToString(BelongModule module)
{
    switch (module) {
    case BelongModule::perception:
        return "perception";
    case BelongModule::mappingLocalization:
        return "mappingLocalization";
    case BelongModule::perceptionMappingLocalization:
        return "perceptionMappingLocalization";
    case BelongModule::fullModule:
        return "fullModule";
    case BelongModule::planning:
        return "planning";
    case BelongModule::underhardWare:
        return "underhardWare";
    case BelongModule::mappingPlanning:
        return "mappingPlanning";
    default:
        return "UNKNOWN";
    }
}
std::string RelatedStatusFieldToString(RelatedStatusField field)
{
    switch (field) {
    case RelatedStatusField::none:
        return "none";
    case RelatedStatusField::lidarFault:
        return "lidarFault";
    case RelatedStatusField::rtkFault:
        return "rtkFault";
    case RelatedStatusField::imuFault:
        return "imuFault";
    case RelatedStatusField::mappingFault:
        return "mappingFault";
    case RelatedStatusField::localizationFault:
        return "localizationFault";
    case RelatedStatusField::relocalizationFault:
        return "relocalizationFault";
    case RelatedStatusField::navigationFault:
        return "navigationFault";
    case RelatedStatusField::soc:
        return "soc";
    case RelatedStatusField::vol:
        return "vol";
    case RelatedStatusField::current:
        return "current";
    case RelatedStatusField::temp:
        return "temp";
    case RelatedStatusField::motionTimeout:
        return "motionTimeout";
    case RelatedStatusField::motorOvercurrent:
        return "motorOvercurrent";
    case RelatedStatusField::batteryCommError:
        return "batteryCommError";
    case RelatedStatusField::jointStartupError:
        return "jointStartupError";
    case RelatedStatusField::mcuCommError:
        return "mcuCommError";
    case RelatedStatusField::motorCommError:
        return "motorCommError";
    default:
        return "UNKNOWN";
    }
}

#endif // ROBOT_STATUS_H