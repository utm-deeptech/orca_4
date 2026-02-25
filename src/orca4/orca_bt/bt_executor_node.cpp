 
#include <chrono>
#include <fstream>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class BtExecutorNode : public rclcpp::Node
{
public:
  BtExecutorNode()
  : Node("bt_executor_node")
  {
  
    this->declare_parameter<std::string>("tree_file", "");
    this->declare_parameter<double>("tick_rate_hz", 10.0);
    this->declare_parameter<std::string>("node_models_output_file", "bt_node_models.xml");
    this->declare_parameter<bool>("enable_cout_logger", true);

    tree_file_ = this->get_parameter("tree_file").as_string();
    tick_rate_hz_ = this->get_parameter("tick_rate_hz").as_double();
    models_output_file_ = this->get_parameter("node_models_output_file").as_string();
    enable_cout_logger_ = this->get_parameter("enable_cout_logger").as_bool();

    if (tree_file_.empty()) {
      RCLCPP_FATAL(this->get_logger(),
        "Parameter 'tree_file' is not set. Cannot load a behavior tree.");
      throw std::runtime_error("tree_file parameter is required");
    }

    if (tick_rate_hz_ <= 0.0) {
      RCLCPP_WARN(this->get_logger(),
        "tick_rate_hz must be > 0. Defaulting to 10 Hz.");
      tick_rate_hz_ = 10.0;
    }

    //Register BT Nodes
    
    register_bt_nodes();

    //Export node models for Groot2 
    export_node_models();

    //Load tree 
    try {
      tree_ = factory_.createTreeFromFile(tree_file_);
      RCLCPP_INFO(this->get_logger(), "Loaded behavior tree from: %s", tree_file_.c_str());
    } catch (const std::exception & e) {
      RCLCPP_FATAL(this->get_logger(), "Failed to load tree: %s", e.what());
      throw;
    }

    
    if (enable_cout_logger_) {
      cout_logger_ = std::make_shared<BT::StdCoutLogger>(tree_);
    }

  
    auto period = std::chrono::duration<double>(1.0 / tick_rate_hz_);
    auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(period);

    tick_timer_ = this->create_wall_timer(
      period_ns,
      std::bind(&BtExecutorNode::tick_tree, this));

    RCLCPP_INFO(this->get_logger(),
      "BT executor started. Ticking at %.1f Hz.", tick_rate_hz_);
  }

  ~BtExecutorNode()
  {
    
    if (tree_.rootNode()) {
      tree_.haltTree();
    }
  }

private:
  //  all custom BT node types here
 
  void register_bt_nodes()
  {
 

    RCLCPP_INFO(this->get_logger(),
      "BT node registration complete. (No custom nodes registered yet.)");
  }

  void export_node_models()
  {
    try {
      std::string xml_models = BT::writeTreeNodesModelXML(factory_);
      std::ofstream out(models_output_file_);
      if (!out.is_open()) {
        RCLCPP_WARN(this->get_logger(),
          "Could not open '%s' for writing node models.",
          models_output_file_.c_str());
        return;
      }
      out << xml_models;
      out.close();
      RCLCPP_INFO(this->get_logger(),
        "Groot2 node models written to: %s", models_output_file_.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(), "Failed to export node models: %s", e.what());
    }
  }
─
  void tick_tree()
  {
    if (!tree_.rootNode()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Tree has no root node. Skipping tick.");
      return;
    }

    BT::NodeStatus status = tree_.tickOnce();

    switch (status) {
      case BT::NodeStatus::RUNNING:
       
        break;

      case BT::NodeStatus::SUCCESS:
        RCLCPP_INFO(this->get_logger(), "Behavior tree returned SUCCESS. Halting.");
        tree_.haltTree();
        tick_timer_->cancel();
        break;

      case BT::NodeStatus::FAILURE:
        RCLCPP_WARN(this->get_logger(), "Behavior tree returned FAILURE. Halting.");
        tree_.haltTree();
        tick_timer_->cancel();
        break;

      default:
        break;
    }
  }

 
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  std::shared_ptr<BT::StdCoutLogger> cout_logger_;
  rclcpp::TimerBase::SharedPtr tick_timer_;

  std::string tree_file_;
  double tick_rate_hz_;
  std::string models_output_file_;
  bool enable_cout_logger_;
};



int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<BtExecutorNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("bt_executor_node"),
      "Fatal error during startup: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
