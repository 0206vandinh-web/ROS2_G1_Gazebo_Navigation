#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <mutex>
#include <sstream>
#include <vector>
namespace gazebo {
class G1Mirror : public ModelPlugin {
  physics::ModelPtr model_; gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr sub_;
  event::ConnectionPtr update_; std::mutex lock_;
  geometry_msgs::msg::PoseArray::SharedPtr latest_;
  std::vector<physics::LinkPtr> links_;
  static ignition::math::Pose3d convert(const geometry_msgs::msg::Pose &p) {
    return ignition::math::Pose3d(ignition::math::Vector3d(p.position.x,p.position.y,p.position.z),ignition::math::Quaterniond(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z));
  }
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_=model; node_=gazebo_ros::Node::Get(sdf);
    if(!sdf->HasElement("mesh_links")) {gzerr << "G1 mirror: no mesh_links\n"; return;}
    auto elem=sdf->GetElement("mesh_links");
    std::istringstream ss(elem->Get<std::string>()); std::string name;
    while(ss>>name){auto l=model_->GetLink(name); if(!l){gzerr<<"Missing mesh link "<<name<<"\n";return;} links_.push_back(l);}
    sub_=node_->create_subscription<geometry_msgs::msg::PoseArray>("/g1_walk/poses",rclcpp::QoS(1).best_effort(),[this](geometry_msgs::msg::PoseArray::SharedPtr msg){std::lock_guard<std::mutex> guard(lock_);latest_=msg;});
    update_=event::Events::ConnectWorldUpdateBegin([this](const gazebo::common::UpdateInfo &){
      geometry_msgs::msg::PoseArray::SharedPtr msg;
      {std::lock_guard<std::mutex> guard(lock_);msg.swap(latest_);}
      if(!msg || msg->poses.size()!=links_.size()+1)return;
      model_->SetWorldPose(convert(msg->poses[0]));
      for(size_t i=0;i<links_.size();++i)links_[i]->SetWorldPose(convert(msg->poses[i+1]));
    });
    RCLCPP_INFO(node_->get_logger(),"G1 mirror ready: %zu mesh links",links_.size());
  }
};
GZ_REGISTER_MODEL_PLUGIN(G1Mirror)
}
