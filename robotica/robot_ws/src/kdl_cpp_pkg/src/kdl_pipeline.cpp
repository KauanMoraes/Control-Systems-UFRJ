!#/usr/bin/env python3
#include rclpy
#include rclpy.node
#include PyKDL

KDL::Tree robot_tree;
KDL::Chain chain;
kdl_parser::treeFromString(robot_description, robot_tree);
robot_tree.getChain("base_link", "tool0", chain);