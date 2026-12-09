
## 1.建图

# 1.1.启动建图

	# 下行报文	
	{
		"path": "slam_start",			    // string	指令标识
		"cid": "123456789",					// string	设备序列号
		"mapId": "",						// string	地图ID
		"time": "2025-07-30 17:00:00" 		// string 	发送时间或触发时间
	}
	# 上行报文
	{
		"path": "slam_start",			    // string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789",				// string	设备序列号
			"mapId": "",					// string	地图ID
		}
	}

# 1.2.停止建图

	# 下行报文	
	{
		"path": "slam_stop",			    // string	指令标识
		"cid": "123456789",					// string	设备序列号
		"time": "2025-07-30 17:00:00" 		// string 	发送时间或触发时间
	}
	# 上行报文
	{
		"path": "slam_stop",
		"code": "00",
		"data": {
			"cid": "123456789",				// string	设备序列号
			"mapId": "",					// string	地图ID
		}
	}

# 1.3.实时点云上传

	# 上行报文
	{
		"path": "upload_realtime_point_cloud",     		// string	指令标识
		"code": "00",
		"data": {
			"url": "url/xxx.pcd",						// string	点云pcd文件上传文件服务器返回地址
			"cid": "123456789"							// string	设备序列号
		}
	}

# 1.4.实时地图文件上传

	# 上行报文
	{
		"path": "upload_realtime_map",     		    // string	指令标识
		"code": "00",
		"data": {
			"url": "url/xxx.pgm",						// string	地图pgm文件上传文件服务器返回地址
			"cid": "123456789"							// string	设备序列号
		}
	}

# 1.4.关键帧点云上传 【暂不实现】

	# 上行报文
	{
		"path": "upload_keyframe",				// string	指令标识
		"code": "00",
		"data": {
			"frameId": 12345,					// int	帧序号
			"pose": {
				"position": {					// position: 位置坐标
					"x": 1.234,
					"y": 5.678,
					"z": 0.0
				},
				"orientation": {				// orientation: 姿态四元数
					"x": 0.0,
					"y": 0.0,
					"z": 0.707,
					"w": 0.707
				}
			},
			"url": "url/xxx.pcd",				// string	点云pcd文件上传文件服务器返回地址
			"cid": "123456789"					// string	设备序列号
		}
	}

# 1.5.关键帧位姿更新上传 【暂不实现】

	# 上行报文
	{
		"path": "upload_resolve_poses",   		// string	指令标识
		"code": "00",
		"data": {
			"keyPoses": [						// 数组	关键帧位姿
				{
					"frameId": 12345,			// int	帧序号
					"position": {				// position: 位置坐标，单位为米
						"x": 1.234,
						"y": 5.678,
						"z": 0.0
					},
					"orientation": {			// orientation: 姿态四元数。
						"x": 0.0,
						"y": 0.0,
						"z": 0.707,
						"w": 0.707
					}
				}
			],
			"cid": "123456789",					// string	设备序列号
		}
	}

# 1.6.设备端建图完成地图上传

	# 上行报文
	{
	   "path": "upload_maps",							// string	指令标识
	   "code": "00",
	   "data": {
			"pcdUrl": "url/cloud_map.pcd",     			// string	点云pcd文件上传文件服务器返回地址
			"txtUrl": "url/pose.txt",   				// string	pose.txt文件上传文件服务器返回地址， 路径点 需要沟通
			"pgmUrl": "url/map.pgm",					// string	map.pgm文件上传文件服务器返回地址
			"yamlUrl": "url/map.yaml",					// string	map.yaml文件上传文件服务器返回地址
			"mapId": "10",								// string	地图ID
			"cid": "123456789"							// string	设备序列号
		}
	}

# 1.7.设置融合后地图接口 【暂不实现】

	# 下行报文
	{
		"path": "download_fusion_map",			    // string	指令标识
		"pcdUrl": "url/cloud_map.pcd",				// string	点云pcd文件下载文件服务器返回地址
		"txtUrl": "url/pose.txt",					// string	pose.txt文件下载文件服务器返回地址
		"pgmUrl": "url/map.pgm",					// string	map.pgm文件下载文件服务器返回地址
		"yamlUrl": "url/map.yaml",					// string	map.yaml文件下载文件服务器返回地址
		"cid": "123456789"							// string	设备序列号
	}
	
	# 上行报文
	{
		"path": "download_fusion_map",
		"code": "00",
		"data": {
			"cid": "123456789"
		}
	}

# 1.8.设备上报构图启动状态

	# 上行报文
	{
		"path": "upload_mapping_status", 					// string	指令标识
		"code": "00",
		"data": {
			"status": true,									// boolean	true表示构图启动成功 false表示构图启动失败
			"cid": "123456789"							 	// string	设备序列号
		}
	}

## 2.定位

# 2.1.重定位初始点
		在ROS系统中，重定位的初始点通常通过下发位姿信息（Position和Orientation）来指定机器狗在地图中的起始位置。该信息可以用JSON格式封装
	
	# 下行报文
	{
		"path": "relocate_pose",						// string	指令标识
		"cid": "123456789",							 	// string	设备序列号
        "mapId": "10"                                   // string   地图id
		"pose": {
			"position": {								// position: 位置坐标，单位为米。
				"x": 1.234,
				"y": 5.678,
				"z": 0.0
			},
			"orientation": {							// orientation: 姿态四元数。
				"x": 0.0,
				"y": 0.0,
				"z": 0.707,
				"w": 0.707
			}
		}
	}
	
	# 上行报文
	{
		"path": "relocate_pose",
		"code": "00",
		"data": {
			"cid": "123456789",
			"mapId": "10"
		}
	}

# 2.2.重定位状态上报

	# 上行报文
	{
		"path": "relocalize_status",    					 // string	指令标识
		"code": "00",
		"data": {
			"status": true,									// boolean	true表示重定位成功, false表示重定位失败
			"mapId": "10",									// string	地图ID
			"cid": "123456789",							 	// string	设备序列号
		}
	}

# 2.3.定位状态上报

	# 上行报文
	{
		"path": "localize_status",    						// string	指令标识
		"code": "00",
		"data": {
			"status": true,									// boolean	true表示定位成功, false表示定位失败
			"mapId": "10",									// string	地图ID
			"cid": "123456789",							 	// string	设备序列号
		}
	}

# 2.4.是否融合RTK 【暂不实现】

	# 上行报文
	{
		"path": "rtk_fusion_status",						// string	指令标识
		"code": "00",
		"data": {
			"status": true,									// boolean	true表示融合RTK, false表示不融合RTK
			"mapId": "10",									// string	地图ID
			"cid": "123456789",							 	// string	设备序列号
		}
	}


## 3.导航

# 3.1.多目标点下发
		多目标点下发功能主要是通过ROS系统实现多个目标点的动态接收、解析和逐步导航，以满足机器狗在复杂任务场景中的多点导航需求。
		
	# 下行报文
	{	
		"path": "multi_goal",							// string	指令标识
		"mapId": "10",									// string	地图ID
		"cid": "123456789",							 	// string	设备序列号
		"planId": "",									// string	路线规划ID
		"targetPoints": [								// 数组		一个数组，包含一组目标点 (target points)的信息，描述机器狗需要移动到的位置和姿态（Orientation）
			{
                "position": {
                    "x": 1.0,								// x、y、z:表示目标点在三维空间中的位置（Position）
                    "y": 2.0,
                    "z": 0.0
                }
				"orientation": {						// orientation:描述目标点的姿态，即目标点的旋转方向，使用四元数表示。
					"w": 1.0,
					"x": 0.0,
					"y": 0.0,
					"z": 0.0
				},
				"timeout": 30							// timeout表示到达某一个目标点后停留时间
			},
			{
                "position": {
                    "x": 3.0,
                    "y": 4.0,
                    "z": 0.0
                }
				"orientation": {
					"w": 1.0,
					"x": 0.0,
					"y": 0.0,
					"z": 0.0
				},
				"timeout": 60
			}
		]
	}

	# 上行报文
	{
		"path": "multi_goal",
		"code": "00",
		"data": {
			"cid": "123456789",
			"mapId": "10",
			"planId": ""									// string	路线规划ID
		}
	}

# 3.2.开始导航

	# 下行报文
	{
		"path": "navigation_start", 					// string	指令标识
		"cid": "123456789"							 	// string	设备序列号
	}
	
	# 上行报文
	{
		"path": "navigation_start",
		"code": "00",
		"data": {
			"cid": "123456789",
			"mapId": "",									// string	地图ID
			"planId": "",									// string	路线规划ID
			"taskId": ""									// string	任务ID
		}
	}

# 3.3.暂停导航
	# 下行报文
	{
		"path": "navigation_pause", 					// string	指令标识
		"cid": "123456789",							 	// string	设备序列号
	}
	
	# 上行报文
	{
		"path": "navigation_pause",
		"code": "00",
		"data": {
			"cid": "123456789",
			"taskId": ""									// string   任务ID
		}
	}

# 3.4.继续导航
	# 下行报文
	{
		"path": "navigation_continue", 					// string	指令标识
		"cid": "123456789"							 	// string	设备序列号
	}
	
	# 上行报文
	{
		"path": "navigation_continue",
		"code": "00",
		"data": {
			"cid": "123456789",                         // string	设备序列号
			"taskId": ""								// string	任务ID
		}
	}

# 3.5.停止导航

	# 下行报文
	{
		"path": "navigation_stop", 						// string	指令标识
		"cid": "123456789",							 	// string	设备序列号
		"mapId": "",									// string	地图ID
		"planId": "",									// string	路线规划ID
		"taskId": "",									// string	任务ID
		"time": "2025-07-30 17:00:00"					// string	发送时间或触发时间
	}
		
	# 上行报文
	{
		"path": "navigation_stop",
		"code": "00",
		"data": {
			"cid": "123456789",	
			"mapId": "",									// string	地图ID
			"planId": "",									// string	路线规划ID
			"taskId": ""									// string	任务ID
		}
	}

# 3.6.到达目标点上报

	# 上行报文
	{
		"path": "goal_reached",    					// string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789",						// string	设备序列号
			"mapId": "10"							// string	地图ID
			"planId": "",							// string	路线规划ID
			"taskId": ""							// string	任务ID
		}
	}

# 3.7.规划路径上报
		包含路径的基本信息和路径点的详细数据。
		
	# 上行报文
	{
		"path": "upload_path",						// string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789",						// string	设备序列号
			"mapId": "10",							// string	地图ID
			"planId": "",							// string	路线规划ID
			"frameId": "map",						// string	表示数据所处的参考坐标系
			"waypoints": [							// 数组 		路径点列表
				{
					"seq": 0,						// int  	seq: 当前路径点的序号，从 0 开始递增。
					"position": {					// object	position: 路径点的位置信息，包含 x, y, z 坐标。
						"x": 1.0,
						"y": 2.0,
						"z": 0.0
					},
					"orientation": {				// object	orientation: 路径点的方向信息，采用四元数表示，包含 x, y, z, w
						"x": 0.0,
						"y": 0.0,
						"z": 0.0,
						"w": 1.0
					}
				},
				{
					"seq": 1,
					"position": {
						"x": 3.0,
						"y": 4.0,
						"z": 0.0
					},
					"orientation": {
						"x": 0.0,
						"y": 0.0,
						"z": 0.0,
						"w": 1.0
					}
				}
			]
		}
	}

# 3.8.设备上报导航节点启动状态

	# 上行报文
	{
		"path": "upload_navigation_status", 			    // string	指令标识
		"code": "00",
		"data": {
			"status": true,									// boolean	true表示导航节点启动成功 false表示导航节点启动失败
			"mapId": "10",									// string	地图ID
			"cid": "123456789"								// string	设备序列号
		}
	}

# 3.9.所有目标点导航完成

	# 上行报文
	{
		"path": "task_completed",							// string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789",								// string	设备序列号
			"taskId": ""									// string	任务ID
		}
	}


# 3.10 机器狗模式切换
    # 下行报文
    {
        "path":"set_robot_mode",                            // string	指令标识
        "cid":"123456",                                     // string	设备序列号
        "mode":"manual"                                     // string   mode有两种：manual 手动， auto 自动
	
    }

	# 上行报文
	{
		"path": "set_robot_mode",
		"code": "00",
		"data": {
			"cid": "123456789",                         // string	设备序列号
            "status": true                              // boolean	true表示模式切换成功，false表示模式切换失败
		}
	}

# 3.11 一键返航
    # 下行报文
    {
        "path":"one_click_return_navigation",               // string	指令标识
        "cid":"123456789",                                  // string	设备序列号
    }

	# 上行报文
	{
		"path": "one_click_return_navigation",
		"code": "00",
		"data": {
			"cid": "123456789"
		}
	}

# 3.12 机器狗回充
    # 下行报文
    {
        "path":"robot_recharge",                    // string	指令标识
        "cid":"123456789",                          // string	设备序列号
        "mapId": "10",							    // string	地图ID
        "targetPoint": {						    // json     回充目标点
            "position": {                           // x、y、z: 表示目标点在三维空间中的位置（position）
                "x": 1.0,								
                "y": 2.0,
                "z": 0.0
            }
            "orientation": {						
                "w": 1.0,
                "x": 0.0,
                "y": 0.0,
                "z": 0.0
            }
        }
    }

	# 上行报文
	{
		"path": "robot_recharge",
		"code": "00",
		"data": {
			"cid": "123456789",                         // string	设备序列号
		}
	}

# 3.13 导航异常消息上报
	# 上行报文
	{
		"path": "navigation_exception_msg",
		"code": "00",
		"data": {
			"cid": "123456789",                         // string	设备序列号
            "msg": ""                                   // string   异常消息内容
		}
	}


## 4.地图管理

# 4.1.设置当前正在使用的地图

	# 下行报文
	{
		"path": "set_current_map",  					// string	指令标识
		"pcdUrl": "url/cloud_map.pcd",					// string	点云pcd文件下载文件服务器返回地址
		"txtUrl": "url/pose.txt",						// string	pose.txt文件下载文件服务器返回地址
		"pgmUrl": "url/map.pgm",						// string	map.pgm文件下载文件服务器返回地址
		"yamlUrl": "url/map.yaml",						// string	map.yaml文件下载文件服务器返回地址
        "mapId": ""                                     // 地图id
		"cid": "123456789"								// string	设备序列号
	}
	
	# 上行报文
	{
		"path": "set_current_map",
		"code": "00",
		"data": {
			"cid": "123456789",
            "mapId": ""                                     // 地图id
		}
	}

# 4.2.获取当前正在使用的地图

	# 下行报文
	{
		"path": "get_current_map",						// string	指令标识
		"cid": "123456789"								// string	设备序列号
	}

	# 上行报文
	{	
		"path": "get_current_map",							// string	指令标识
		"code": "00",
		"data": {
			//"pcdUrl": "url/cloud_map.pcd",				// string	点云pcd文件下载文件服务器返回地址
			//"txtUrl": "url/pose.txt",						// string	pose.txt文件下载文件服务器返回地址
			//"pgmUrl": "url/map.pgm",						// string	map.pgm文件下载文件服务器返回地址
			//"yamlUrl": "url/map.yaml",					// string	map.yaml文件下载文件服务器返回地址
			"cid": "123456789",								// string	设备序列号
			"mapId": "1";
		}
	}

# 4.3.编辑(保存)当前正在使用的pgm导航地图

	# 下行报文
	{
		"path": "edit_current_map",					        // string	指令标识
		"pgmUrl": "url/map.pgm",							// string	map.pgm文件下载文件服务器返回地址
		"yamlUrl": "url/map.pgm",							// string	map.yaml文件下载文件服务器返回地址
        "mapId": ""                                         // 地图id
		"cid": "123456789"									// string	设备序列号
	}
	
	# 上行报文
	{
		"path": "edit_current_map",				    // string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789"						// string	设备序列号
            "mapId": ""                             // 地图id
		}
	}


## 5.状态

# 5.1.机器狗实时位置和里程信息上报

	# 上行报文
	{
		"path": "robot_status",						// string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789",						// string	设备序列号
			"mapId": "10", 							// string	地图ID
            "planId": "",							// string	路线规划ID
			"fdjzt": 0,  							// int 		fdjzt（发动机状态）:1（启动）、2（熄火）
			"curTravelDistance": 1.23,           	// int		单次开机里程
			"totalTravelDistance": 2.45,          	// int		累计里程
            "mode":"manual",                        // string       mode有两种：manual 手动， auto 自动
            "navStatus": ""                         // string  导航状态: none 未导航，runing 导航中，pause 暂停中
            "slamStatus": true,                     // boolean      true表示正在建图，false表示未建图
			"linearVelocity": {				        // 3 个坐标轴（X、Y、Z）上的线速度
              "x": 0.0,                        	    // 当前 X 轴线速度 (m/s)
              "y": 0.0,                        	    // 当前 Y 轴线速度 (m/s)
              "z": 0.0                         	    // 当前 Z 轴线速度 (m/s)
            },
            "angularVelocity": {				    // 3 个坐标轴（X、Y、Z）上的角速度
				  "x": 0.0,                        	// 当前 X 轴角速度 (rad/s)
				  "y": 0.0,                        	// 当前 Y 轴角速度 (rad/s)
				  "z": 0.0                         	// 当前 Z 轴角速度 (rad/s)
				},
			"position": {							// 机器狗在三维空间中的位置（单位：米）
              "x": 0.0,                        	    // 当前 X 坐标 (m)
              "y": 0.0,                        	    // 当前 Y 坐标 (m)
              "z": 0.0                         	   // 当前 Z 坐标 (m)
            },
            "orientation": {					// roll, pitch, yaw: 表示机器狗的滚转角、俯仰角和偏航角
              "roll": 0.0,                     	// 当前 roll 值 (rad)
              "pitch": 0.0,                    	// 当前 pitch 值 (rad)
              "yaw": 0.0                       	// 当前 yaw 值 (rad)
			}
		}
	}

# 5.2.机器狗运控指令
    # 下行报文
    {
        "path": "manual_control",		        // string	指令标识
        "cid": "123456789",				        // string	设备序列号
        "speed": 0.8					        // float	速度
        "action": ""   					        // string   控制命令，
                                                // "stand_up"        站立
                                                // "stand_down"      卧下  
                                                // "move_forward"    前进
                                                // "move_backward    后退
                                                // "turn_left"       左转
                                                // "turn_right"      右转
                                                // "shift_left"      左平移
                                                // "shift_right"     右平移
                                                // "stop"            停止移动
    
    }

    # 上行报文
    {
        "path": "manual_control",				// string	指令标识
        "code": "00",
        "data": {
            "cid": "123456789"				   // string	设备序列号
            "action": ""                       // string    控制命令
        }
    }


## 6.业务接口

# 6.1.NRTK账号设置接口 【暂不实现】

	# 下行报文
	{
		"path": "set_nrtk",  							// string	指令标识
		"cid": "123456789",								// string	设备序列号
		"serverIp": "xxx.xxx.xxx.xxx",					// string	RTK基站IP地址
		"port": "xxxx",									// string	RTK基站端口
		"mountPoint": "xxxxxxx",						// string	挂载点
		"username": "xxxxxx",							// string	用户名
		"password": "xxxxxxxxx"							// string	密码
	}

	# 上行报文
	{
		"path": "set_nrtk",								// string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789"							// string	设备序列号
		}
	}

# 6.2.NRTK账号查询接口 【暂不实现】

	# 下行报文
	{
		"path": "get_nrtk",								// string	指令标识
		"cid": "123456789"								// string	设备序列号
	}
	
	# 上行报文
	{
		"path": "get_nrtk",									// string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789",								// string	设备序列号
			"serverIp": "xxx.xxx.xxx.xxx",					// string	RTK基站IP地址
			"port": "xxxx",									// string	RTK基站端口
			"mountPoint": "xxxxxxx",						// string	挂载点
			"username": "xxxxxx",							// string	用户名
			"password": "xxxxxxxxx"							// string	密码
		}
	}

# 6.3.设置机器狗最大导航速度 【暂不实现】

	# 下行报文
	{
		"path": "set_max_speed",					    // string	指令标识
		"cid": "123456789",								// string	设备序列号
		"maxSpeed": 1.0								// float	最大速度
	}
	
	# 上行报文
	{
		"path": "set_max_speed",							// string	指令标识
		"code": "00",
		"data": {
			"cid": "123456789"								// string	设备序列号
		}
	}


## 7.机器狗故障处理

# 7.1.故障上报
    # 上行报文
    {
        "path":"fault_report", 					        // string 指令标识
        "code": "00"
        "data": {
            "cid": "123456789",							// string 机器狗设备标识
            "faultId": "",                              // string 故障id
            "faultCode": "F001",						// string 故障编码
            "faultName": "",							// string 故障名称
            "faultLevel": "", 							// string 故障等级，1: 轻微，2: 严重，3: 致命
            "belongModule": "",							// string 故障所属的模块，通常分为
                                                                //	perception: 感知
                                                                //	mappingLocalization: 建图定位  																
                                                                //	perceptionMappingLocalization: 感知建图定位
                                                                //	fullModule: 全模块
                                                                //  planning: 规划
                                                                //  underHardware: 底层硬件
            "relatedStatusField":"" 					// string 关联状态字段	       	   															
                                                                //  none: 无
                                                                //	lidarFault: 激光雷达故障
                                                                //	rtkFault: RTK故障
                                                                //	imuFault: imu故障
                                                                //	mappingFault: 建图故障
                                                                //	localizationFault: 定位故障
                                                                //	navigationFault: 导航故障
                                                                //	soc: 低电量
                                                                //	vol: 电压异常
                                                                //	current: 工作电流过大
                                                                //	temp: 电机高温
                                                                //	motionTimeout: 运动超时故障
                                                                //	motorOvercurrent: 电机过流故障
                                                                //	batteryCommError: 电池通信故障
                                                                //	jointStartupError: 关节启动故障
                                                                // 	mcuCommError: MCU通信故障
                                                                //	motorCommError:	电机通信故障
        }
    }

# 7.2 故障解除
    # 上行报文
    {
        "path":"fault_release", 					    // string 指令标识
        "code": "00"
        "data": {
            "cid": "123456789",							// string 机器狗设备标识
            "faultId": "",                              // string 故障id
            "faultCode": "F001"						    // string 故障编码
        }
    }
