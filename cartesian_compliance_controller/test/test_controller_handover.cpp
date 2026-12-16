#include <cartesian_compliance_controller/cartesian_compliance_controller.h>
#include <gtest/gtest.h>
#include <array>
#include <memory>
#include <sstream>
namespace cartesian_compliance_controller {
struct AirborneControllerTestAccess {
  static auto pose(CartesianComplianceController & c) { return c.m_target_frame; }
  static bool active(CartesianComplianceController & c) { return c.m_handover_active.load(); }
  static double force(CartesianComplianceController & c) { return c.computeForceError()[2]; }
  static void forceMessage(CartesianComplianceController & c, int64_t stamp, double z) {
    auto msg=std::make_shared<geometry_msgs::msg::WrenchStamped>();
    msg->header.stamp=rclcpp::Time(stamp); msg->wrench.force.z=z;
    c.targetWrenchCallback(msg);
  }
  static auto error(CartesianComplianceController & c) { return c.m_last_error; }
  static void seedError(CartesianComplianceController & c) { c.m_last_error.setConstant(12.); }
  static void poseMessage(CartesianComplianceController & c, int64_t stamp, double x) {
    auto msg=std::make_shared<geometry_msgs::msg::PoseStamped>();
    msg->header.frame_id="base"; msg->header.stamp=rclcpp::Time(stamp);
    msg->pose.position.x=x; msg->pose.orientation.w=1.;
    c.targetFrameCallback(msg);
  }
};
class ControllerHandoverTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0,nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    std::ostringstream xml; xml<<"<robot name='test'><link name='base'/>";
    std::vector<std::string> names;
    for(int i=1;i<=6;++i) {
      names.push_back("j"+std::to_string(i));
      xml<<"<link name='l"<<i<<"'><inertial><mass value='1'/><inertia ixx='.01' iyy='.01' izz='.01' ixy='0' ixz='0' iyz='0'/></inertial></link>";
      xml<<"<joint name='j"<<i<<"' type='revolute'><parent link='"<<(i==1?"base":"l"+std::to_string(i-1))<<"'/><child link='l"<<i<<"'/><origin xyz='0 0 .1'/><axis xyz='0 0 1'/><limit lower='-3' upper='3' velocity='1' effort='100'/></joint>";
    }
    xml<<"</robot>";
    ASSERT_EQ(c.init("handover_test"),controller_interface::return_type::OK);
    c.get_node()->set_parameters({rclcpp::Parameter("robot_description",xml.str()),
      rclcpp::Parameter("robot_base_link","base"),rclcpp::Parameter("end_effector_link","l6"),
      rclcpp::Parameter("compliance_ref_link","l6"),rclcpp::Parameter("ft_sensor_ref_link","l6"),
      rclcpp::Parameter("joints",names),rclcpp::Parameter("command_interfaces",std::vector<std::string>{"position"}),
      rclcpp::Parameter("stiffness_in_base_frame",true)});
    ASSERT_EQ(c.on_configure(rclcpp_lifecycle::State()),controller_interface::CallbackReturn::SUCCESS);
    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    for(int i=0;i<6;++i) {
      commands.push_back(std::make_unique<hardware_interface::CommandInterface>(names[i],"position",&command[i]));
      states.push_back(std::make_unique<hardware_interface::StateInterface>(names[i],"position",&q[i]));
      loaned_commands.emplace_back(*commands.back()); loaned_states.emplace_back(*states.back());
    }
    c.assign_interfaces(std::move(loaned_commands),std::move(loaned_states));
    ASSERT_EQ(c.on_activate(rclcpp_lifecycle::State()),controller_interface::CallbackReturn::SUCCESS);
    activated=true;
  }
  void TearDown() override { if(activated) c.on_deactivate(rclcpp_lifecycle::State()); }
  bool activated=false;
  std::array<double,6> q{},command{};
  std::vector<std::unique_ptr<hardware_interface::CommandInterface>> commands;
  std::vector<std::unique_ptr<hardware_interface::StateInterface>> states;
  CartesianComplianceController c;
};
TEST_F(ControllerHandoverTest, CapturesMeasuredPoseRejectsQueuedTargetsAndBlendsContinuously) {
  const int64_t start=c.get_node()->now().nanoseconds();
  q[0]=.2; // Measured state changes after activation, before the handover.
  AirborneControllerTestAccess::poseMessage(c,start-1,1.0);
  AirborneControllerTestAccess::seedError(c);
  AirborneControllerTestAccess::forceMessage(c,start-1,11.);
  c.get_node()->set_parameter(rclcpp::Parameter("force_feedback_enabled",false));
  c.update(rclcpp::Time(start),rclcpp::Duration::from_seconds(.01));
  EXPECT_TRUE(AirborneControllerTestAccess::active(c));
  EXPECT_DOUBLE_EQ(AirborneControllerTestAccess::force(c),0.);
  EXPECT_NEAR(AirborneControllerTestAccess::pose(c).p.x(),0.,1e-9);
  EXPECT_NEAR(AirborneControllerTestAccess::pose(c).p.z(),.6,1e-9);
  EXPECT_NEAR(AirborneControllerTestAccess::pose(c).M(0,0),std::cos(.2),1e-9);
  EXPECT_DOUBLE_EQ(AirborneControllerTestAccess::error(c)[0],12.);
  AirborneControllerTestAccess::poseMessage(c,start+1,2.);
  AirborneControllerTestAccess::forceMessage(c,start+1,99.);
  EXPECT_DOUBLE_EQ(AirborneControllerTestAccess::force(c),0.);
  EXPECT_NEAR(AirborneControllerTestAccess::pose(c).p.x(),0.,1e-9);
  for(int i=1;i<=32;++i) c.update(rclcpp::Time(start+i*10000000LL),rclcpp::Duration::from_seconds(.01));
  EXPECT_FALSE(AirborneControllerTestAccess::active(c));
  AirborneControllerTestAccess::poseMessage(c,start+1,3.);
  AirborneControllerTestAccess::forceMessage(c,start+1,7.);
  EXPECT_DOUBLE_EQ(AirborneControllerTestAccess::force(c),0.);
  EXPECT_NEAR(AirborneControllerTestAccess::pose(c).p.x(),0.,1e-9);
  AirborneControllerTestAccess::poseMessage(c,start+400000000LL,.1);
  EXPECT_NEAR(AirborneControllerTestAccess::pose(c).p.x(),.1,1e-9);
  AirborneControllerTestAccess::forceMessage(c,start+400000000LL,4.);
  EXPECT_DOUBLE_EQ(AirborneControllerTestAccess::force(c),4.);
}
}
