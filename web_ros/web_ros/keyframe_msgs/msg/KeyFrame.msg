# KeyFrame data message containing pose and point cloud
std_msgs/Header header

string robot_id
string area_id
uint64 keyframe_id

# Pose information
geometry_msgs/Pose pose

# Point cloud data in body frame (undistorted)
sensor_msgs/PointCloud2 pointcloud

# Timestamp of the keyframe
builtin_interfaces/Time timestamp

 