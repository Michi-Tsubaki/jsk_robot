#include <ros/ros.h>
#include <rclcpp/rclcpp.hpp>
#include <ros1_bridge/bridge.hpp>
#include <string>
#include <vector>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ros::init(argc, argv, "baxter_bridge", ros::init_options::NoSigintHandler);
  ros::NodeHandle ros1;
  auto ros2 = std::make_shared<rclcpp::Node>("baxter_bridge");
  std::vector<ros1_bridge::Bridge1to2Handles> topics;
  std::vector<std::unique_ptr<ros1_bridge::ActionFactoryInterface>> actions;
  auto topic = [&](const std::string & name, const std::string & type,
      const rclcpp::QoS & qos = rclcpp::QoS(10)) {
      auto slash = type.find('/');
      auto ros2_type = type.substr(0, slash) + "/msg" + type.substr(slash);
      topics.push_back(ros1_bridge::create_bridge_from_1_to_2(
        ros1, ros2, type, name, 100, ros2_type, name, qos));
    };
  auto action = [&](const std::string & name, const std::string & type) {
      auto factory = ros1_bridge::get_action_factory("ros1", "control_msgs", type);
      if (!factory) {throw std::runtime_error("No action bridge for " + type);}
      factory->create_server_client(ros1, ros2, name);
      actions.push_back(std::move(factory));
    };
  topic("/robot/joint_states", "sensor_msgs/JointState", rclcpp::SensorDataQoS());
  topic("/baxter/moveit_joint_states", "sensor_msgs/JointState", rclcpp::SensorDataQoS());
  topic("/baxter/robot_enabled", "std_msgs/Bool");
  topic("/tf", "tf2_msgs/TFMessage", rclcpp::QoS(100));
  topic("/tf_static", "tf2_msgs/TFMessage", rclcpp::QoS(100).transient_local());
  for (const std::string side : {"left", "right"}) {
    const auto base = "/baxter/" + side;
    topic(base + "/endpoint_pose", "geometry_msgs/PoseStamped");
    topic(base + "/endpoint_twist", "geometry_msgs/TwistStamped");
    topic(base + "/endpoint_wrench", "geometry_msgs/WrenchStamped");
    topic(base + "/gripper_state", "sensor_msgs/JointState");
    topic(base + "/gripper_status", "diagnostic_msgs/DiagnosticArray");
    const auto camera = "/cameras/" + side + "_hand_camera/";
    topic(camera + "image", "sensor_msgs/Image", rclcpp::SensorDataQoS());
    topic(camera + "camera_info", "sensor_msgs/CameraInfo", rclcpp::SensorDataQoS());
    topic("/robot/range/" + side + "_hand_range/state", "sensor_msgs/Range", rclcpp::SensorDataQoS());
    action("/robot/limb/" + side + "/follow_joint_trajectory", "FollowJointTrajectory");
    action("/robot/end_effector/" + side + "_gripper/gripper_action", "GripperCommand");
  }
  ros::AsyncSpinner spinner(4);
  spinner.start();
  rclcpp::spin(ros2);
  for (auto & action : actions) {action->shutdown();}
  spinner.stop();
  ros::shutdown();
  rclcpp::shutdown();
  return 0;
}
