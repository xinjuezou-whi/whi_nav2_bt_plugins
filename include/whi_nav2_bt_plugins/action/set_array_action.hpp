/******************************************************************
set array data behavior tree action plugin under ROS 2

Features:
- read and write io ports
- xxx

Written by Xinjue Zou, xinjue.zou.whi@gmail.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2026-12-23: Initial version
2025-xx-xx: xxx
******************************************************************/
#pragma once
#include <nav2_behavior_tree/bt_action_node.hpp>
#include <rclcpp/rclcpp.hpp>

#include <whi_interfaces/srv/whi_srv_set_array.hpp>

namespace whi_nav2_bt_plugins
{
    class SetArray : public BT::SyncActionNode
    {
    public:
        SetArray(const std::string& XmlTagName, const BT::NodeConfiguration& Config);

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<std::string>("set_array_service", "qrcode_virtual_transform", "Service name of set array request"),
                BT::InputPort<std::vector<float>>("data", std::vector<float>(), "Value to set to IO port"),
            };
        }

        BT::NodeStatus tick() override;

    private:
        rclcpp::Node::SharedPtr node_;
		rclcpp::Client<whi_interfaces::srv::WhiSrvSetArray>::SharedPtr set_array_client_{ nullptr };
		std::string set_array_service_{ "qrcode_virtual_transform"};
        std::vector<float> data_{};
    };
} // namespace whi_nav2_bt_plugins
