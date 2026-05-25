/**
 * scheduler_node.cpp — 行为树调度器节点
 *
 * Phase 2 完整实现，当前为框架 stub。
 *
 * 职责:
 *   - 加载行为树 XML
 *   - 执行 BT tick
 *   - 发布 BT 状态
 *   - 管理 Task Queue
 */

#include <ros/ros.h>
#include "drgs/robot/robot_registry.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "drgs_scheduler");
    ros::NodeHandle nh;

    ROS_INFO("DRGS Scheduler Node: initializing...");

    // 加载机器人插件
    std::string robot_type;
    nh.param("robot_type", robot_type, std::string("baxter"));
    
    if (RobotRegistry::instance().hasType(robot_type)) {
        ROS_INFO("Scheduler: robot type '%s' registered, ready to create", 
                 robot_type.c_str());
    } else {
        ROS_WARN("Scheduler: robot type '%s' not registered", robot_type.c_str());
    }

    // Phase 2: 加载 BT XML + 创建行为树
    // Phase 3: Task Queue + Multi-thread 调度

    ROS_INFO("DRGS Scheduler Node: ready");
    ros::spin();

    return 0;
}
