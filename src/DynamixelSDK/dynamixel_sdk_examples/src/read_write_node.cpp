// Copyright 2021 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/*******************************************************************************
// This example is written for DYNAMIXEL X(excluding XL-320) and MX(2.0) series with U2D2.
// For other series, please refer to the product eManual and modify the Control Table addresses and other definitions.
// To test this example, please follow the commands below.
//
// Open terminal #1
// $ ros2 run dynamixel_sdk_examples read_write_node
//
// Open terminal #2 (run one of below commands at a time)
// $ ros2 topic pub -1 /set_position dynamixel_sdk_custom_interfaces/SetPosition "{id: 1, position: 1000}"
// $ ros2 service call /get_position dynamixel_sdk_custom_interfaces/srv/GetPosition "id: 1"
//
// Author: Will Son
*******************************************************************************/

#include <cstdio>
#include <memory>
#include <string>

#include "dynamixel_sdk/dynamixel_sdk.h"
#include "dynamixel_sdk_custom_interfaces/msg/set_position.hpp"
#include "dynamixel_sdk_custom_interfaces/srv/get_position.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/cmdline_parser.h"

#include "read_write_node.hpp"

#define ADDR_MX_MIN_ANGLE 6
#define ADDR_MX_MAX_ANGLE 8
#define ADDR_SHUTDOWN 18
#define ADDR_GOAL_POSITION 30
#define ADDR_PRESENT_POSITION 36

#define LEN_GOAL_POSITION 2

#define PROTOCOL_VERSION 1.0
#define BAUDRATE 1000000
#define DEVICE_NAME "/dev/SerialDynamixel"

dynamixel::PortHandler * portHandler;
dynamixel::PacketHandler * packetHandler;

uint8_t dxl_error = 0;
int dxl_comm_result = COMM_TX_FAIL;
bool dxl_addparam_result = false; 

ReadWriteNode::ReadWriteNode()
  :Node("read_write_node")
{
  RCLCPP_INFO(this->get_logger(), "Run read write node");

  this->declare_parameter("qos_depth", 10);
  int8_t qos_depth = 0;
  this->get_parameter("qos_depth", qos_depth);

  const auto QOS_RKL10V = rclcpp::QoS(rclcpp::KeepLast(qos_depth)).reliable().durability_volatile();

  // Arrêt propre : sur tirette=2 (fin/arrêt général), le nœud se coupe lui-même
  // (rclcpp::shutdown -> rclcpp::spin rend la main -> sortie propre du main).
  tirette_subscriber_ = this->create_subscription<std_msgs::msg::Int8>(
    "tirette", rclcpp::QoS(rclcpp::KeepLast(10)),
    [this](const std_msgs::msg::Int8::SharedPtr msg) -> void
    {
      if (msg->data == 2) {
        RCLCPP_INFO(this->get_logger(), "tirette=2 : arret propre de read_write_node");
        rclcpp::shutdown();
      }
    });

  set_position_subscriber_ = this->create_subscription<SetPosition>("set_position",
                                                                    QOS_RKL10V,
                                                                    [this](const SetPosition::SharedPtr msg) -> void
    {
      /*
      for(int i = 0; i < msg->id.size(); i++)
      {
        uint16_t anglemin_value = (unsigned int) msg->anglemin[i];  // Convert int16 -> uint16
        dxl_comm_result = packetHandler->write2ByteTxRx(portHandler,
                                      (uint8_t) msg->id[i],
                                      ADDR_MX_MIN_ANGLE,
                                      anglemin_value,
                                      &dxl_error);

        if(dxl_comm_result != COMM_SUCCESS)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getTxRxResult(dxl_comm_result));
        }
        else if(dxl_error != 0)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getRxPacketError(dxl_error));
        }

        uint16_t anglemax_value = (unsigned int) msg->anglemax[i];  // Convert int16 -> uint16
        dxl_comm_result = packetHandler->write2ByteTxRx(portHandler,
                                      (uint8_t) msg->id[i],
                                      ADDR_MX_MAX_ANGLE,
                                      anglemax_value,
                                      &dxl_error);

        if(dxl_comm_result != COMM_SUCCESS)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getTxRxResult(dxl_comm_result));
        }
        else if(dxl_error != 0)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getRxPacketError(dxl_error));
        }

        dxl_comm_result = packetHandler->write1ByteTxRx(portHandler,
                                      (uint8_t) msg->id[i],
                                      ADDR_SHUTDOWN,
                                      0,
                                      &dxl_error);

        if(dxl_comm_result != COMM_SUCCESS)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getTxRxResult(dxl_comm_result));
        }
        else if(dxl_error != 0)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getRxPacketError(dxl_error));
        }
      }
      */
      
      if(msg->id.size() > 1)
      {
        dynamixel::GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION);

        uint8_t param_goal_position[4];

        for(int i = 0; i < msg->id.size(); i++)
        {
          param_goal_position[0] = DXL_LOBYTE(DXL_LOWORD(msg->position[i]));
          param_goal_position[1] = DXL_HIBYTE(DXL_LOWORD(msg->position[i]));
          param_goal_position[2] = DXL_LOBYTE(DXL_HIWORD(msg->position[i]));
          param_goal_position[3] = DXL_HIBYTE(DXL_HIWORD(msg->position[i]));

          groupSyncWrite.addParam(msg->id[i], param_goal_position);
        }

        dxl_comm_result = groupSyncWrite.txPacket();

        if(dxl_comm_result != COMM_SUCCESS)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getTxRxResult(dxl_comm_result));
        }
        else if(dxl_error != 0)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getRxPacketError(dxl_error));
        }
      }
      else
      {
        uint16_t goal_position = (unsigned int) msg->position[0];  // Convert int16 -> uint16
        dxl_comm_result = packetHandler->write2ByteTxRx(portHandler,
                                      (uint8_t) msg->id[0],
                                      ADDR_GOAL_POSITION,
                                      goal_position,
                                      &dxl_error);

        if(dxl_comm_result != COMM_SUCCESS)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getTxRxResult(dxl_comm_result));
        }
        else if(dxl_error != 0)
        {
          RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getRxPacketError(dxl_error));
        }
      }
    }
  );







  auto get_present_position = [this](const std::shared_ptr<GetPosition::Request> request,
                                    std::shared_ptr<GetPosition::Response> response) -> void
    {
      dxl_comm_result = packetHandler->read2ByteTxRx(portHandler,
                                                    (uint8_t) request->id,
                                                    ADDR_PRESENT_POSITION,
                                                    reinterpret_cast<uint16_t *>(&present_position),
                                                    &dxl_error);

      if(dxl_comm_result != COMM_SUCCESS)
      {
        RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getTxRxResult(dxl_comm_result));
      }
      else if(dxl_error != 0)
      {
        RCLCPP_INFO(this->get_logger(), "%s", packetHandler->getRxPacketError(dxl_error));
      }
      response->position = present_position;
    };

  get_position_server_ = create_service<GetPosition>("get_position", get_present_position);
}





ReadWriteNode::~ReadWriteNode()
{
}





int main(int argc, char * argv[])
{
  portHandler = dynamixel::PortHandler::getPortHandler(DEVICE_NAME);
  packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  // Open Serial Port
  dxl_comm_result = portHandler->openPort();
  if(dxl_comm_result == false)
  {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"), "Failed to open the port!");
    return -1;
  }
  else
  {
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"), "Succeeded to open the port.");
  }

  // Set the baudrate of the serial port (use DYNAMIXEL Baudrate)
  dxl_comm_result = portHandler->setBaudRate(BAUDRATE);
  if(dxl_comm_result == false)
  {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"), "Failed to set the baudrate!");
    return -1;
  }
  else
  {
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"), "Succeeded to set the baudrate.");
  }

  rclcpp::init(argc, argv);

  auto readwritenode = std::make_shared<ReadWriteNode>();
  rclcpp::spin(readwritenode);
  rclcpp::shutdown();

  return 0;
}
