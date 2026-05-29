#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace
{
constexpr std::array<const char*, 6> kJointNames = {"j1", "j2", "j3", "j4", "j5", "j6"};
constexpr std::array<double, 6> kHomeQpos = {
    0.0,
    -M_PI / 2.0,
    M_PI / 2.0,
    0.0,
    M_PI / 2.0,
    0.0,
};
constexpr std::array<double, 6> kKp = {80.0, 80.0, 60.0, 20.0, 15.0, 10.0};
constexpr std::array<double, 6> kKd = {20.0, 20.0, 15.0, 5.0, 4.0, 3.0};
constexpr std::array<double, 6> kDamping = {20.0, 20.0, 15.0, 4.0, 2.5, 2.0};
constexpr std::array<double, 6> kEffortLimits = {150.0, 150.0, 150.0, 28.0, 28.0, 28.0};

struct Options
{
  fs::path model_path = "FR5_SIM/simulation/models/fr5.xml";
  bool headless = false;
  double seconds = 10.0;
};

struct ViewerState
{
  mjModel* model = nullptr;
  mjData* data = nullptr;
  mjvCamera camera{};
  mjvOption option{};
  mjvScene scene{};
  mjrContext context{};
  bool button_left = false;
  bool button_middle = false;
  bool button_right = false;
  double last_x = 0.0;
  double last_y = 0.0;
};

struct ControlState
{
  std::array<double, 6> target_q = kHomeQpos;
  double joint_step = 0.05;
};

ViewerState* g_viewer = nullptr;
ControlState* g_control = nullptr;

Options parse_args(int argc, char** argv)
{
  Options options;
  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "--headless")
    {
      options.headless = true;
    }
    else if (arg == "--seconds" && i + 1 < argc)
    {
      options.seconds = std::stod(argv[++i]);
    }
    else if (arg == "--model" && i + 1 < argc)
    {
      options.model_path = argv[++i];
    }
    else
    {
      throw std::runtime_error("Unknown or incomplete argument: " + arg);
    }
  }
  return options;
}

void apply_joint_target_control(
    const mjModel* model,
    mjData* data,
    const std::array<int, 6>& dof_ids,
    const std::array<int, 6>& qpos_ids,
    const std::array<double, 6>& target_q)
{
  mj_rnePostConstraint(model, data);
  std::fill(data->qfrc_applied, data->qfrc_applied + model->nv, 0.0);
  for (std::size_t i = 0; i < kJointNames.size(); ++i)
  {
    const int dof_id = dof_ids[i];
    const int qpos_id = qpos_ids[i];
    const double q = data->qpos[qpos_id];
    const double dq = data->qvel[dof_id];
    const double tau =
        data->qfrc_bias[dof_id] + kKp[i] * (target_q[i] - q) - kKd[i] * dq;
    const double limit = kEffortLimits[i];
    data->qfrc_applied[dof_id] = std::clamp(tau, -limit, limit);
  }
}

void print_keyboard_help()
{
  std::cout
      << "FR5 MuJoCo keyboard control\n"
      << "  q / a : j1 + / -\n"
      << "  w / s : j2 + / -\n"
      << "  e / d : j3 + / -\n"
      << "  r / f : j4 + / -\n"
      << "  t / g : j5 + / -\n"
      << "  y / h : j6 + / -\n"
      << "  z     : reset target to home pose\n"
      << "  p     : print current target_q\n"
      << "  /     : print this help again\n";
}

void print_target_q()
{
  if (!g_control)
  {
    return;
  }

  std::cout << "target_q:";
  for (double value : g_control->target_q)
  {
    std::cout << ' ' << value;
  }
  std::cout << '\n';
}

void mouse_button_callback(GLFWwindow* window, int button, int act, int mods)
{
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
  (void)button;
  (void)act;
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

void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
  (void)window;
  (void)scancode;
  (void)mods;

  if (!g_control || (action != GLFW_PRESS && action != GLFW_REPEAT))
  {
    return;
  }

  auto adjust_joint = [&](std::size_t index, double delta)
  {
    g_control->target_q[index] += delta;
    std::cout << "Updated " << kJointNames[index] << " target to " << g_control->target_q[index] << '\n';
  };

  switch (key)
  {
    case GLFW_KEY_Q: adjust_joint(0, g_control->joint_step); break;
    case GLFW_KEY_A: adjust_joint(0, -g_control->joint_step); break;
    case GLFW_KEY_W: adjust_joint(1, g_control->joint_step); break;
    case GLFW_KEY_S: adjust_joint(1, -g_control->joint_step); break;
    case GLFW_KEY_E: adjust_joint(2, g_control->joint_step); break;
    case GLFW_KEY_D: adjust_joint(2, -g_control->joint_step); break;
    case GLFW_KEY_R: adjust_joint(3, g_control->joint_step); break;
    case GLFW_KEY_F: adjust_joint(3, -g_control->joint_step); break;
    case GLFW_KEY_T: adjust_joint(4, g_control->joint_step); break;
    case GLFW_KEY_G: adjust_joint(4, -g_control->joint_step); break;
    case GLFW_KEY_Y: adjust_joint(5, g_control->joint_step); break;
    case GLFW_KEY_H: adjust_joint(5, -g_control->joint_step); break;
    case GLFW_KEY_Z:
      g_control->target_q = kHomeQpos;
      std::cout << "target_q reset to home pose.\n";
      print_target_q();
      break;
    case GLFW_KEY_P:
      print_target_q();
      break;
    case GLFW_KEY_SLASH:
      print_keyboard_help();
      break;
    default:
      break;
  }
}
}  // namespace

int main(int argc, char** argv)
{
  try
  {
    const Options options = parse_args(argc, argv);
    const fs::path model_path = fs::absolute(options.model_path);
    if (!fs::exists(model_path))
    {
      std::cerr << "Model file not found: " << model_path << '\n';
      return 1;
    }

    char error[1024] = {0};
    mjModel* model = mj_loadXML(model_path.string().c_str(), nullptr, error, sizeof(error));
    if (!model)
    {
      std::cerr << "Failed to load MuJoCo model: " << error << '\n';
      return 1;
    }

    mjData* data = mj_makeData(model);
    if (!data)
    {
      std::cerr << "Failed to allocate MuJoCo data.\n";
      mj_deleteModel(model);
      return 1;
    }

    std::array<int, 6> joint_ids{};
    std::array<int, 6> dof_ids{};
    std::array<int, 6> qpos_ids{};
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      joint_ids[i] = mj_name2id(model, mjOBJ_JOINT, kJointNames[i]);
      if (joint_ids[i] < 0)
      {
        std::cerr << "Joint not found in model: " << kJointNames[i] << '\n';
        mj_deleteData(data);
        mj_deleteModel(model);
        return 1;
      }
      dof_ids[i] = model->jnt_dofadr[joint_ids[i]];
      qpos_ids[i] = model->jnt_qposadr[joint_ids[i]];
    }

    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
      model->dof_damping[dof_ids[i]] = std::max(model->dof_damping[dof_ids[i]], kDamping[i]);
      data->qpos[qpos_ids[i]] = kHomeQpos[i];
    }
    std::fill(data->qvel, data->qvel + model->nv, 0.0);
    mj_forward(model, data);

    ControlState control;

    if (options.headless)
    {
      const int steps = static_cast<int>(options.seconds / model->opt.timestep);
      for (int step = 0; step < steps; ++step)
      {
        apply_joint_target_control(model, data, dof_ids, qpos_ids, control.target_q);
        mj_step(model, data);
      }

      std::cout << "Final qpos:";
      for (std::size_t i = 0; i < qpos_ids.size(); ++i)
      {
        std::cout << ' ' << data->qpos[qpos_ids[i]];
      }
      std::cout << '\n';
    }
    else
    {
      if (!glfwInit())
      {
        std::cerr << "Failed to initialize GLFW.\n";
        mj_deleteData(data);
        mj_deleteModel(model);
        return 1;
      }

      GLFWwindow* window = glfwCreateWindow(1280, 960, "FR5 MuJoCo Viewer", nullptr, nullptr);
      if (!window)
      {
        std::cerr << "Failed to create GLFW window.\n";
        glfwTerminate();
        mj_deleteData(data);
        mj_deleteModel(model);
        return 1;
      }

      glfwMakeContextCurrent(window);
      glfwSwapInterval(1);

      ViewerState viewer;
      viewer.model = model;
      viewer.data = data;
      mjv_defaultCamera(&viewer.camera);
      mjv_defaultOption(&viewer.option);
      mjv_defaultScene(&viewer.scene);
      mjr_defaultContext(&viewer.context);
      mjv_makeScene(model, &viewer.scene, 2000);
      mjr_makeContext(model, &viewer.context, mjFONTSCALE_150);
      g_viewer = &viewer;
      g_control = &control;

      glfwSetMouseButtonCallback(window, mouse_button_callback);
      glfwSetCursorPosCallback(window, cursor_position_callback);
      glfwSetScrollCallback(window, scroll_callback);
      glfwSetKeyCallback(window, key_callback);

      print_keyboard_help();
      print_target_q();

      while (!glfwWindowShouldClose(window))
      {
        const auto step_start = std::chrono::steady_clock::now();
        apply_joint_target_control(model, data, dof_ids, qpos_ids, control.target_q);
        mj_step(model, data);

        mjrRect viewport{0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjv_updateScene(
            model,
            data,
            &viewer.option,
            nullptr,
            &viewer.camera,
            mjCAT_ALL,
            &viewer.scene);
        mjr_render(viewport, &viewer.scene, &viewer.context);

        glfwSwapBuffers(window);
        glfwPollEvents();

        const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - step_start;
        const double sleep_seconds = model->opt.timestep - elapsed.count();
        if (sleep_seconds > 0.0)
        {
          std::this_thread::sleep_for(std::chrono::duration<double>(sleep_seconds));
        }
      }

      g_control = nullptr;
      g_viewer = nullptr;
      mjr_freeContext(&viewer.context);
      mjv_freeScene(&viewer.scene);
      glfwDestroyWindow(window);
      glfwTerminate();
    }

    mj_deleteData(data);
    mj_deleteModel(model);
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
  }
}
