#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace fs = std::filesystem;

namespace
{
constexpr std::array<const char*, 6> kJointNames = {"j1", "j2", "j3", "j4", "j5", "j6"};
constexpr const char* kDefaultEeBodyName = "wrist3_link";
constexpr const char* kDefaultRcmReferenceBodyName = "endoscope_clamp_reference_link";
constexpr std::array<double, 6> kHomeQpos = {
    0.0,
    -M_PI / 2.0,
    M_PI / 2.0,
    0.0,
    M_PI / 2.0,
    0.0,
};
constexpr std::array<double, 6> kDefaultLowerLimits = {
    -3.0543, -4.6251, -2.8274, -4.6251, -3.0543, -3.0543};
constexpr std::array<double, 6> kDefaultUpperLimits = {
    3.0543, 1.4835, 2.8274, 1.4835, 3.0543, 3.0543};

template <typename T>
T get_or_declare_parameter(
    rclcpp::Node& node,
    const std::string& name,
    const T& default_value)
{
  if (node.has_parameter(name))
  {
    return node.get_parameter(name).get_value<T>();
  }
  return node.declare_parameter<T>(name, default_value);
}

std::vector<double> get_or_declare_vector_parameter(
    rclcpp::Node& node,
    const std::string& name,
    const std::vector<double>& default_value)
{
  if (node.has_parameter(name))
  {
    return node.get_parameter(name).get_value<std::vector<double>>();
  }
  return node.declare_parameter<std::vector<double>>(name, default_value);
}

fs::path resolve_model_path(const fs::path& candidate)
{
  if (candidate.is_absolute() && fs::exists(candidate))
  {
    return candidate;
  }

  const fs::path cwd_candidate = fs::current_path() / candidate;
  if (fs::exists(cwd_candidate))
  {
    return fs::canonical(cwd_candidate);
  }

  fs::path probe = fs::current_path();
  while (!probe.empty())
  {
    const fs::path nested = probe / candidate;
    if (fs::exists(nested))
    {
      return fs::canonical(nested);
    }
    if (probe == probe.root_path())
    {
      break;
    }
    probe = probe.parent_path();
  }

  throw std::runtime_error("Could not resolve MuJoCo model path: " + candidate.string());
}

struct ViewerState
{
  mjModel* model = nullptr;
  mjvCamera camera{};
  mjvOption option{};
  mjvScene scene{};
  mjrContext context{};
  GLFWwindow* window = nullptr;
  bool button_left = false;
  bool button_middle = false;
  bool button_right = false;
  bool w_down = false;
  bool a_down = false;
  bool s_down = false;
  bool d_down = false;
  bool q_down = false;
  bool e_down = false;
  double last_x = 0.0;
  double last_y = 0.0;
};

ViewerState* g_viewer = nullptr;

void mouse_button_callback(GLFWwindow* window, int button, int action, int mods)
{
  (void)button;
  (void)action;
  (void)mods;
  if (!g_viewer)
  {
    return;
  }

  g_viewer->button_left =
      glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  g_viewer->button_middle =
      glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
  g_viewer->button_right =
      glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
  glfwGetCursorPos(window, &g_viewer->last_x, &g_viewer->last_y);
}

void cursor_position_callback(GLFWwindow* window, double xpos, double ypos)
{
  if (!g_viewer)
  {
    return;
  }

  const double dx = xpos - g_viewer->last_x;
  const double dy = ypos - g_viewer->last_y;
  g_viewer->last_x = xpos;
  g_viewer->last_y = ypos;

  if (!g_viewer->button_left && !g_viewer->button_middle && !g_viewer->button_right)
  {
    return;
  }

  int width = 0;
  int height = 0;
  glfwGetWindowSize(window, &width, &height);
  const bool shift_pressed =
      glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
      glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;

  mjtMouse action;
  if (g_viewer->button_right)
  {
    action = shift_pressed ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  }
  else if (g_viewer->button_left)
  {
    action = shift_pressed ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  }
  else
  {
    action = mjMOUSE_ZOOM;
  }

  mjv_moveCamera(
      g_viewer->model,
      action,
      dx / static_cast<double>(height),
      dy / static_cast<double>(height),
      &g_viewer->scene,
      &g_viewer->camera);
}

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
  (void)window;
  (void)xoffset;
  if (!g_viewer)
  {
    return;
  }

  mjv_moveCamera(
      g_viewer->model,
      mjMOUSE_ZOOM,
      0.0,
      -0.05 * yoffset,
      &g_viewer->scene,
      &g_viewer->camera);
}

void print_keyboard_help()
{
  std::cout
      << "MuJoCo keyboard teleop\n"
      << "  w / s : +x / -x\n"
      << "  a / d : +y / -y\n"
      << "  q / e : +z / -z\n"
      << "  h     : print this help\n";
}

void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
  (void)window;
  (void)scancode;
  (void)mods;
  if (!g_viewer)
  {
    return;
  }

  const bool pressed = action != GLFW_RELEASE;
  switch (key)
  {
    case GLFW_KEY_W:
      g_viewer->w_down = pressed;
      break;
    case GLFW_KEY_A:
      g_viewer->a_down = pressed;
      break;
    case GLFW_KEY_S:
      g_viewer->s_down = pressed;
      break;
    case GLFW_KEY_D:
      g_viewer->d_down = pressed;
      break;
    case GLFW_KEY_Q:
      g_viewer->q_down = pressed;
      break;
    case GLFW_KEY_E:
      g_viewer->e_down = pressed;
      break;
    default:
      break;
  }

  if (key == GLFW_KEY_H && action == GLFW_PRESS)
  {
    print_keyboard_help();
  }
}
}  // namespace

namespace fr5_simulation_bridge
{
class Fr5MujocoPositionViewerBridgeNode : public rclcpp::Node
{
public:
  Fr5MujocoPositionViewerBridgeNode()
  : rclcpp::Node("fr5_mujoco_position_viewer_bridge_node")
  {
    model_path_ = get_or_declare_parameter<std::string>(
        *this, "model_path", "FR5_SIM/simulation/models/fr5.xml");
    desired_topic_ = get_or_declare_parameter<std::string>(*this, "desired_topic", "desired_q");
    target_topic_ = get_or_declare_parameter<std::string>(*this, "target_topic", "target_q");
    current_q_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_q_topic", "current_q");
    current_dq_topic_ =
        get_or_declare_parameter<std::string>(*this, "current_dq_topic", "current_dq");
    control_period_ = get_or_declare_parameter<double>(*this, "control_period", 0.008);
    command_timeout_ = get_or_declare_parameter<double>(*this, "command_timeout", 0.2);
    render_period_ = get_or_declare_parameter<double>(*this, "render_period", 1.0 / 60.0);
    cartesian_speed_ = get_or_declare_parameter<double>(*this, "cartesian_speed", 1.0);
    publish_home_once_ = get_or_declare_parameter<bool>(*this, "publish_home_once", true);
    use_camera_origin_for_target_ = get_or_declare_parameter<bool>(*this, "use_camera_origin_for_target", true);
    camera_to_end_effector_translation_mm_ = get_or_declare_vector_parameter(
        *this, "camera_to_end_effector_translation_mm", {0.0, 0.0, 0.0});
    viewer_title_ = get_or_declare_parameter<std::string>(
        *this, "viewer_title", "FR5 MuJoCo Position Bridge");
    publish_camera_image_ = get_or_declare_parameter<bool>(*this, "publish_camera_image", true);
    camera_image_topic_ =
        get_or_declare_parameter<std::string>(*this, "camera_image_topic", "camera/image_raw");
    policy_camera_name_ =
        get_or_declare_parameter<std::string>(*this, "policy_camera_name", "pi0_tip_camera");
    camera_image_width_ = get_or_declare_parameter<int>(*this, "camera_image_width", 224);
    camera_image_height_ = get_or_declare_parameter<int>(*this, "camera_image_height", 224);
    window_width_ = get_or_declare_parameter<int>(*this, "window_width", 1400);
    window_height_ = get_or_declare_parameter<int>(*this, "window_height", 900);
    ee_body_name_ = get_or_declare_parameter<std::string>(*this, "ee_body_name", kDefaultEeBodyName);
    show_rcm_marker_ = get_or_declare_parameter<bool>(*this, "show_rcm_marker", true);
    rcm_reference_body_name_ = get_or_declare_parameter<std::string>(
        *this, "rcm_reference_body_name", kDefaultRcmReferenceBodyName);
    rcm_point_offset_local_ = get_or_declare_vector_parameter(
        *this, "rcm_point_offset_local", {0.0, 0.0, 0.17});
    rcm_marker_radius_ = get_or_declare_parameter<double>(*this, "rcm_marker_radius", 0.016);
    use_absolute_rcm_marker_ = get_or_declare_parameter<bool>(*this, "use_absolute_rcm_marker", true);
    if (rcm_point_offset_local_.size() != 3)
    {
      throw std::runtime_error("rcm_point_offset_local must contain exactly 3 elements.");
    }
    if (camera_to_end_effector_translation_mm_.size() != 3)
    {
      throw std::runtime_error("camera_to_end_effector_translation_mm must contain exactly 3 elements.");
    }
    lower_limits_ = get_or_declare_vector_parameter(
        *this,
        "lower_limits",
        std::vector<double>(kDefaultLowerLimits.begin(), kDefaultLowerLimits.end()));
    upper_limits_ = get_or_declare_vector_parameter(
        *this,
        "upper_limits",
        std::vector<double>(kDefaultUpperLimits.begin(), kDefaultUpperLimits.end()));
    validate_size(lower_limits_, "lower_limits");
    validate_size(upper_limits_, "upper_limits");

    load_model();
    initialize_joint_indices();
    reset_to_home();
    initialize_absolute_rcm_marker_point();

    desired_q_.assign(kHomeQpos.begin(), kHomeQpos.end());

    desired_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        desired_topic_,
        10,
        std::bind(&Fr5MujocoPositionViewerBridgeNode::desired_callback, this, std::placeholders::_1));
    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(target_topic_, 10);
    current_q_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_q_topic_, 10);
    current_dq_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(current_dq_topic_, 10);
    if (publish_camera_image_)
    {
      camera_image_pub_ = create_publisher<sensor_msgs::msg::Image>(camera_image_topic_, 10);
    }

    if (publish_home_once_)
    {
      publish_state();
    }
  }

  ~Fr5MujocoPositionViewerBridgeNode() override
  {
    shutdown_viewer();
    if (data_)
    {
      mj_deleteData(data_);
      data_ = nullptr;
    }
    if (model_)
    {
      mj_deleteModel(model_);
      model_ = nullptr;
    }
  }

  void initialize_viewer()
  {
    if (!glfwInit())
    {
      throw std::runtime_error("Failed to initialize GLFW.");
    }

    viewer_.window = glfwCreateWindow(
        window_width_, window_height_, viewer_title_.c_str(), nullptr, nullptr);
    if (!viewer_.window)
    {
      glfwTerminate();
      throw std::runtime_error("Failed to create MuJoCo viewer window.");
    }

    glfwMakeContextCurrent(viewer_.window);
    glfwSwapInterval(1);

    viewer_.model = model_;
    mjv_defaultCamera(&viewer_.camera);
    mjv_defaultCamera(&policy_camera_);
    policy_camera_.type = mjCAMERA_FIXED;
    policy_camera_.fixedcamid = policy_camera_id_;
    mjv_defaultOption(&viewer_.option);
    mjv_defaultScene(&viewer_.scene);
    mjr_defaultContext(&viewer_.context);
    mjv_makeScene(model_, &viewer_.scene, 2000);
    mjr_makeContext(model_, &viewer_.context, mjFONTSCALE_150);

    g_viewer = &viewer_;
    glfwSetMouseButtonCallback(viewer_.window, mouse_button_callback);
    glfwSetCursorPosCallback(viewer_.window, cursor_position_callback);
    glfwSetScrollCallback(viewer_.window, scroll_callback);
    glfwSetKeyCallback(viewer_.window, key_callback);

    print_keyboard_help();

    RCLCPP_INFO(
        get_logger(),
        "FR5 MuJoCo position viewer bridge ready. model=%s target_topic=%s desired_topic=%s current_q_topic=%s current_dq_topic=%s dt=%.4f render_period=%.4f cartesian_speed=%.3f camera_topic=%s direct_position_mode=true show_rcm_marker=%s use_camera_origin_for_target=%s",
        resolved_model_path_.c_str(),
        target_topic_.c_str(),
        desired_topic_.c_str(),
        current_q_topic_.c_str(),
        current_dq_topic_.c_str(),
        control_period_,
        render_period_,
        cartesian_speed_,
        publish_camera_image_ ? camera_image_topic_.c_str() : "(disabled)",
        show_rcm_marker_ ? "true" : "false",
        use_camera_origin_for_target_ ? "true" : "false");
  }

  bool viewer_is_open() const
  {
    return viewer_.window && !glfwWindowShouldClose(viewer_.window);
  }

  double control_period() const
  {
    return control_period_;
  }

  double render_period() const
  {
    return render_period_;
  }

  void step_simulation()
  {
    publish_keyboard_target_if_needed();

    const bool has_recent_desired =
        last_desired_time_ &&
        (this->now() - *last_desired_time_).seconds() <= command_timeout_;
    if (!has_recent_desired)
    {
      freeze_robot();
      publish_state();
      return;
    }

    apply_direct_position_command();
    publish_state();
  }

  void render_viewer()
  {
    if (!viewer_.window)
    {
      return;
    }

    mjrRect viewport{0, 0, 0, 0};
    glfwGetFramebufferSize(viewer_.window, &viewport.width, &viewport.height);

    mjv_updateScene(
        model_,
        data_,
        &viewer_.option,
        nullptr,
        &viewer_.camera,
        mjCAT_ALL,
        &viewer_.scene);
    append_rcm_marker_to_scene();
    append_camera_marker_to_scene();
    mjr_render(viewport, &viewer_.scene, &viewer_.context);
    glfwSwapBuffers(viewer_.window);
    publish_camera_image();
    glfwPollEvents();
  }

private:
  void validate_size(const std::vector<double>& values, const std::string& name) const
  {
    if (values.size() != kJointNames.size())
    {
      throw std::runtime_error(name + " must contain exactly 6 elements.");
    }
  }

  void load_model()
  {
    const fs::path resolved = resolve_model_path(fs::path(model_path_));
    resolved_model_path_ = resolved.string();

    char error[1024] = {0};
    model_ = mj_loadXML(resolved_model_path_.c_str(), nullptr, error, sizeof(error));
    if (!model_)
    {
      throw std::runtime_error(std::string("Failed to load MuJoCo model: ") + error);
    }

    data_ = mj_makeData(model_);
    if (!data_)
    {
      throw std::runtime_error("Failed to create MuJoCo data.");
    }
  }

  void initialize_joint_indices()
  {
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      const int joint_id = mj_name2id(model_, mjOBJ_JOINT, kJointNames[i]);
      if (joint_id < 0)
      {
        throw std::runtime_error(std::string("Could not find joint in MuJoCo model: ") + kJointNames[i]);
      }

      qpos_ids_[i] = model_->jnt_qposadr[joint_id];
      dof_ids_[i] = model_->jnt_dofadr[joint_id];
    }

    ee_body_id_ = mj_name2id(model_, mjOBJ_BODY, ee_body_name_.c_str());
    if (ee_body_id_ < 0)
    {
      throw std::runtime_error("Could not find end-effector body in MuJoCo model: " + ee_body_name_);
    }

    rcm_reference_body_id_ = mj_name2id(model_, mjOBJ_BODY, rcm_reference_body_name_.c_str());
    if (show_rcm_marker_ && rcm_reference_body_id_ < 0)
    {
      throw std::runtime_error("Could not find RCM reference body in MuJoCo model: " + rcm_reference_body_name_);
    }

    policy_camera_id_ = mj_name2id(model_, mjOBJ_CAMERA, policy_camera_name_.c_str());
    if (publish_camera_image_ && policy_camera_id_ < 0)
    {
      throw std::runtime_error("Could not find policy camera in MuJoCo model: " + policy_camera_name_);
    }
  }

  void reset_to_home()
  {
    mj_resetData(model_, data_);
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      data_->qpos[qpos_ids_[i]] = kHomeQpos[i];
      data_->qvel[dof_ids_[i]] = 0.0;
    }
    mj_forward(model_, data_);
  }

  void initialize_absolute_rcm_marker_point()
  {
    if (!show_rcm_marker_ || !use_absolute_rcm_marker_ || rcm_reference_body_id_ < 0)
    {
      return;
    }

    const mjtNum* xpos = data_->xpos + 3 * rcm_reference_body_id_;
    const mjtNum* xmat = data_->xmat + 9 * rcm_reference_body_id_;
    absolute_rcm_marker_world_pos_ = compute_world_point_from_local_offset(xpos, xmat, rcm_point_offset_local_);

    RCLCPP_INFO(
        get_logger(),
        "Initialized absolute RCM marker at base coordinates [%.4f, %.4f, %.4f]",
        (*absolute_rcm_marker_world_pos_)[0],
        (*absolute_rcm_marker_world_pos_)[1],
        (*absolute_rcm_marker_world_pos_)[2]);
  }

  void shutdown_viewer()
  {
    if (viewer_.window)
    {
      glfwDestroyWindow(viewer_.window);
      viewer_.window = nullptr;
    }

    mjr_freeContext(&viewer_.context);
    mjv_freeScene(&viewer_.scene);

    if (g_viewer == &viewer_)
    {
      g_viewer = nullptr;
    }
    glfwTerminate();
  }

  void desired_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    validate_size(msg->data, "desired_q message");
    desired_q_ = msg->data;
    last_desired_time_ = this->now();
    RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        500,
        "Received desired_q: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
        desired_q_[0],
        desired_q_[1],
        desired_q_[2],
        desired_q_[3],
        desired_q_[4],
        desired_q_[5]);
  }

  void publish_keyboard_target_if_needed()
  {
    if (!viewer_.window)
    {
      return;
    }

    const double step = cartesian_speed_ * control_period_;
    double dx = 0.0;
    double dy = 0.0;
    double dz = 0.0;
    if (viewer_.w_down) dx += step;
    if (viewer_.s_down) dx -= step;
    if (viewer_.a_down) dy += step;
    if (viewer_.d_down) dy -= step;
    if (viewer_.q_down) dz += step;
    if (viewer_.e_down) dz -= step;

    if (dx == 0.0 && dy == 0.0 && dz == 0.0)
    {
      return;
    }

    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";

    const mjtNum* xpos = data_->xpos + 3 * ee_body_id_;
    const mjtNum* xmat = data_->xmat + 9 * ee_body_id_;

    const auto target_origin = compute_target_origin_in_base(xpos, xmat);
    msg.pose.position.x = target_origin[0] + dx;
    msg.pose.position.y = target_origin[1] + dy;
    msg.pose.position.z = target_origin[2] + dz;

    Eigen::Matrix3d rotation;
    rotation << xmat[0], xmat[1], xmat[2],
                xmat[3], xmat[4], xmat[5],
                xmat[6], xmat[7], xmat[8];
    const Eigen::Quaterniond q(rotation);
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();

    target_pub_->publish(msg);
  }

  std::array<double, 3> compute_target_origin_in_base(const mjtNum* xpos, const mjtNum* xmat) const
  {
    std::array<double, 3> origin = {
        static_cast<double>(xpos[0]),
        static_cast<double>(xpos[1]),
        static_cast<double>(xpos[2])};

    if (!use_camera_origin_for_target_)
    {
      return origin;
    }

    const double tx = camera_to_end_effector_translation_mm_[0] * 1e-3;
    const double ty = camera_to_end_effector_translation_mm_[1] * 1e-3;
    const double tz = camera_to_end_effector_translation_mm_[2] * 1e-3;

    origin[0] += xmat[0] * tx + xmat[1] * ty + xmat[2] * tz;
    origin[1] += xmat[3] * tx + xmat[4] * ty + xmat[5] * tz;
    origin[2] += xmat[6] * tx + xmat[7] * ty + xmat[8] * tz;
    return origin;
  }

  void apply_direct_position_command()
  {
    double max_abs_delta = 0.0;
    for (std::size_t i = 0; i < desired_q_.size(); ++i)
    {
      const double current_q = data_->qpos[qpos_ids_[i]];
      max_abs_delta = std::max(max_abs_delta, std::abs(desired_q_[i] - current_q));
      data_->qpos[qpos_ids_[i]] =
          std::clamp(desired_q_[i], lower_limits_[i], upper_limits_[i]);
      data_->qvel[dof_ids_[i]] = 0.0;
    }
    mj_forward(model_, data_);
    RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        500,
        "Applied desired_q to MuJoCo. max_abs_joint_delta=%.6f",
        max_abs_delta);
  }

  void publish_state()
  {
    std_msgs::msg::Float64MultiArray q_msg;
    std_msgs::msg::Float64MultiArray dq_msg;
    q_msg.data.resize(kJointNames.size());
    dq_msg.data.resize(kJointNames.size());

    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      q_msg.data[i] = data_->qpos[qpos_ids_[i]];
      dq_msg.data[i] = data_->qvel[dof_ids_[i]];
    }

    current_q_pub_->publish(q_msg);
    current_dq_pub_->publish(dq_msg);
  }

  std::vector<double> get_current_q() const
  {
    std::vector<double> q(kJointNames.size(), 0.0);
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      q[i] = data_->qpos[qpos_ids_[i]];
    }
    return q;
  }

  void freeze_robot()
  {
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      data_->qvel[dof_ids_[i]] = 0.0;
    }
    mj_forward(model_, data_);
  }

  void append_rcm_marker_to_scene()
  {
    if (!show_rcm_marker_ || rcm_reference_body_id_ < 0)
    {
      return;
    }

    if (viewer_.scene.ngeom >= viewer_.scene.maxgeom)
    {
      return;
    }

    std::array<double, 3> world_pos{};
    if (use_absolute_rcm_marker_ && absolute_rcm_marker_world_pos_)
    {
      world_pos = *absolute_rcm_marker_world_pos_;
    }
    else
    {
      const mjtNum* xpos = data_->xpos + 3 * rcm_reference_body_id_;
      const mjtNum* xmat = data_->xmat + 9 * rcm_reference_body_id_;
      world_pos = compute_world_point_from_local_offset(xpos, xmat, rcm_point_offset_local_);
    }

    mjvGeom* geom = viewer_.scene.geoms + viewer_.scene.ngeom;
    const double size[3] = {rcm_marker_radius_, rcm_marker_radius_, rcm_marker_radius_};
    const double mat[9] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0};
    const float rgba[4] = {1.0f, 0.1f, 0.1f, 1.0f};
    mjv_initGeom(
        geom,
        mjGEOM_SPHERE,
        size,
        world_pos.data(),
        mat,
        rgba);
    geom->category = mjCAT_DECOR;
    geom->segid = -1;
    ++viewer_.scene.ngeom;
  }

  void append_camera_marker_to_scene()
  {
    if (policy_camera_id_ < 0)
    {
      return;
    }

    if (viewer_.scene.ngeom >= viewer_.scene.maxgeom)
    {
      return;
    }

    const mjtNum* cam_xpos = data_->cam_xpos + 3 * policy_camera_id_;
    const std::array<double, 3> world_pos = {
        static_cast<double>(cam_xpos[0]),
        static_cast<double>(cam_xpos[1]),
        static_cast<double>(cam_xpos[2])};

    mjvGeom* geom = viewer_.scene.geoms + viewer_.scene.ngeom;
    const double size[3] = {rcm_marker_radius_, rcm_marker_radius_, rcm_marker_radius_};
    const double mat[9] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0};
    const float rgba[4] = {0.1f, 0.2f, 1.0f, 1.0f};
    mjv_initGeom(
        geom,
        mjGEOM_SPHERE,
        size,
        world_pos.data(),
        mat,
        rgba);
    geom->category = mjCAT_DECOR;
    geom->segid = -1;
    ++viewer_.scene.ngeom;
  }

  void publish_camera_image()
  {
    if (!publish_camera_image_ || !camera_image_pub_)
    {
      return;
    }

    mjr_setBuffer(mjFB_OFFSCREEN, &viewer_.context);
    if (viewer_.context.currentBuffer != mjFB_OFFSCREEN)
    {
      RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          5000,
          "MuJoCo offscreen framebuffer is unavailable, camera images will not be published.");
      mjr_setBuffer(mjFB_WINDOW, &viewer_.context);
      return;
    }

    mjrRect viewport{0, 0, camera_image_width_, camera_image_height_};
    mjv_updateScene(
        model_,
        data_,
        &viewer_.option,
        nullptr,
        &policy_camera_,
        mjCAT_ALL,
        &viewer_.scene);
    append_rcm_marker_to_scene();
    append_camera_marker_to_scene();
    mjr_render(viewport, &viewer_.scene, &viewer_.context);

    std::vector<unsigned char> rgb(static_cast<std::size_t>(camera_image_width_ * camera_image_height_ * 3));
    mjr_readPixels(rgb.data(), nullptr, viewport, &viewer_.context);
    mjr_setBuffer(mjFB_WINDOW, &viewer_.context);

    sensor_msgs::msg::Image msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = policy_camera_name_;
    msg.height = static_cast<std::uint32_t>(camera_image_height_);
    msg.width = static_cast<std::uint32_t>(camera_image_width_);
    msg.encoding = "rgb8";
    msg.is_bigendian = false;
    msg.step = static_cast<sensor_msgs::msg::Image::_step_type>(camera_image_width_ * 3);
    msg.data.resize(rgb.size());

    const std::size_t row_bytes = static_cast<std::size_t>(camera_image_width_ * 3);
    for (int row = 0; row < camera_image_height_; ++row)
    {
      const std::size_t src_offset =
          static_cast<std::size_t>(camera_image_height_ - 1 - row) * row_bytes;
      const std::size_t dst_offset = static_cast<std::size_t>(row) * row_bytes;
      std::copy_n(rgb.data() + src_offset, row_bytes, msg.data.data() + dst_offset);
    }

    camera_image_pub_->publish(msg);
  }

  std::array<double, 3> compute_world_point_from_local_offset(
      const mjtNum* xpos,
      const mjtNum* xmat,
      const std::vector<double>& local_offset) const
  {
    return {
        static_cast<double>(xpos[0]) +
            xmat[0] * local_offset[0] +
            xmat[1] * local_offset[1] +
            xmat[2] * local_offset[2],
        static_cast<double>(xpos[1]) +
            xmat[3] * local_offset[0] +
            xmat[4] * local_offset[1] +
            xmat[5] * local_offset[2],
        static_cast<double>(xpos[2]) +
            xmat[6] * local_offset[0] +
            xmat[7] * local_offset[1] +
            xmat[8] * local_offset[2],
    };
  }

  std::string model_path_;
  std::string resolved_model_path_;
  std::string target_topic_;
  std::string desired_topic_;
  std::string current_q_topic_;
  std::string current_dq_topic_;
  std::string camera_image_topic_;
  std::string viewer_title_;
  std::string ee_body_name_;
  std::string policy_camera_name_;
  std::string rcm_reference_body_name_;
  double control_period_{0.008};
  double command_timeout_{0.2};
  double render_period_{1.0 / 60.0};
  double cartesian_speed_{1.0};
  double rcm_marker_radius_{0.016};
  bool publish_home_once_{true};
  bool publish_camera_image_{true};
  bool use_camera_origin_for_target_{true};
  bool show_rcm_marker_{true};
  bool use_absolute_rcm_marker_{true};
  int window_width_{1400};
  int window_height_{900};

  mjModel* model_{nullptr};
  mjData* data_{nullptr};
  ViewerState viewer_{};
  mjvCamera policy_camera_{};
  std::array<int, 6> qpos_ids_{};
  std::array<int, 6> dof_ids_{};
  int ee_body_id_{-1};
  int policy_camera_id_{-1};
  int rcm_reference_body_id_{-1};
  int camera_image_width_{224};
  int camera_image_height_{224};

  std::vector<double> lower_limits_;
  std::vector<double> upper_limits_;
  std::vector<double> camera_to_end_effector_translation_mm_;
  std::vector<double> rcm_point_offset_local_;
  std::vector<double> desired_q_;
  std::optional<std::array<double, 3>> absolute_rcm_marker_world_pos_;
  std::optional<rclcpp::Time> last_desired_time_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr desired_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr camera_image_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_q_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_dq_pub_;
};
}  // namespace fr5_simulation_bridge

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<fr5_simulation_bridge::Fr5MujocoPositionViewerBridgeNode>();
    node->initialize_viewer();

    using steady_clock = std::chrono::steady_clock;
    const auto control_dt =
        std::chrono::duration_cast<steady_clock::duration>(
            std::chrono::duration<double>(node->control_period()));
    const auto render_dt =
        std::chrono::duration_cast<steady_clock::duration>(
            std::chrono::duration<double>(node->render_period()));

    auto next_control = steady_clock::now();
    auto next_render = steady_clock::now();

    while (rclcpp::ok() && node->viewer_is_open())
    {
      rclcpp::spin_some(node);
      const auto now = steady_clock::now();

      while (now >= next_control)
      {
        node->step_simulation();
        next_control += control_dt;
      }

      if (now >= next_render)
      {
        node->render_viewer();
        next_render = now + render_dt;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  catch (const std::exception& e)
  {
    auto logger = rclcpp::get_logger("fr5_mujoco_position_viewer_bridge_node");
    RCLCPP_ERROR(logger, "Failed to start FR5 MuJoCo position viewer bridge: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
