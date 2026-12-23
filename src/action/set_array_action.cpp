/******************************************************************
set array data behavior tree action plugin under ROS 2

Features:
- read and write io ports
- xxx

Written by Xinjue Zou, xinjue.zou.whi@gmail.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

******************************************************************/
#include "whi_nav2_bt_plugins/action/set_array_action.hpp"

namespace whi_nav2_bt_plugins
{
    SetArray::SetArray(const std::string& XmlTagName, const BT::NodeConfiguration& Config)
        : BT::SyncActionNode(XmlTagName, Config)
        , node_(rclcpp::Node::make_shared("set_array_bt"))
    {
        /// node version and copyright announcement
        std::cout << "\nWHI Set Array action bt node VERSION 00.01.1" << std::endl;
        std::cout << "Copyright © 2026-2027 Wheel Hub Intelligent Co.,Ltd. All rights reserved\n" << std::endl;

        getInput("set_array_service", set_array_service_);
        getInput("data", data_);

		auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
		set_array_client_ = node->create_client<whi_interfaces::srv::WhiSrvSetArray>(set_array_service_);
    }

    BT::NodeStatus SetArray::tick()
    {
		if (set_array_client_)
		{
			auto request = std::make_shared<whi_interfaces::srv::WhiSrvSetArray::Request>();
            request->data = data_;
			auto resultFuture = set_array_client_->async_send_request(request);
			if (rclcpp::spin_until_future_complete(config().blackboard->get<rclcpp::Node::SharedPtr>("node"), resultFuture) ==
				rclcpp::FutureReturnCode::SUCCESS)
			{
				auto result = resultFuture.get();
				if (result->success)
				{
                    return BT::NodeStatus::SUCCESS;
                }
                else
                {
                    return BT::NodeStatus::FAILURE;
                }
			}
			else
			{
				RCLCPP_ERROR(config().blackboard->get<rclcpp::Node::SharedPtr>("node")->get_logger(),
					"Failed to call service %s", set_array_service_.c_str());
				return BT::NodeStatus::FAILURE;
			}
		}
		else
		{
			RCLCPP_ERROR(config().blackboard->get<rclcpp::Node::SharedPtr>("node")->get_logger(),
				"Service client for %s is not initialized", set_array_service_.c_str());
			return BT::NodeStatus::FAILURE;
		}
    }
} // namespace whi_nav2_bt_plugins

// Register node
#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<whi_nav2_bt_plugins::SetArray>("SetArray");
}
