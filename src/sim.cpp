#include <iostream>
#include "RobotArm.hpp"
#include "mujoco/mujoco.h"
#include "GLFW/glfw3.h"

/*************************************************************************
*
*                           Global State
*
*************************************************************************/
// MuJoCo model and data
mjModel* model = nullptr;
mjData* data = nullptr;

// Visualization
mjvCamera camera;
mjvOption option;
mjvScene scene;
mjrContext context;

// Mouse interaction state
bool button_left = false;
bool button_middle = false;
bool button_right = false;
double lastx = 0;
double lasty = 0;

// Robot control
RobotArm<6>* robot = nullptr;
Eigen::Vector<double, 6> joint_angles;
constexpr double JOINT_STEP = 0.05; // radians per key press


/*************************************************************************
*
*                      Robot Control Functions
*
*************************************************************************/
void init_robot() {
  // ViperX-300 robot parameters
  Eigen::Matrix4d M {
    {1.0, 0.0, 0.0, 0.536494},
    {0.0, 1.0, 0.0, 0.0     },
    {0.0, 0.0, 1.0, 0.42705 },
    {0.0, 0.0, 0.0, 1.0 }
  };

  Eigen::Matrix<double, 6, 6> Slist {
    {0.0,   0.0,   1.0,      0.0,     0.0,     0.0     },
    {0.0,   1.0,   0.0,   -0.12705,   0.0,     0.0     },
    {0.0,   1.0,   0.0,   -0.42705,   0.0,     0.05955 },
    {1.0,   0.0,   0.0,      0.0,   0.42705,   0.0     },
    {0.0,   1.0,   0.0,   -0.42705,   0.0,     0.35955 },
    {1.0,   0.0,   0.0,      0.0,   0.42705,   0.0     },
  };

  robot = new RobotArm<6>(M, Slist);
  joint_angles.setZero();
}

void update_robot_control() {
  // Update MuJoCo controls from joint angles
  for (int i = 0; i < 6; i++) {
    data->ctrl[i] = joint_angles(i);
  }
}

void reset_robot() {
  joint_angles.setZero();
  mj_resetData(model, data);
  mj_forward(model, data);
}


/*************************************************************************
*
*                          GLFW Callbacks
*
*************************************************************************/
void keyboard(GLFWwindow* window, int key, int scancode, int act, int mods) {
  if (act != GLFW_PRESS && act != GLFW_REPEAT) return;

  // Reset
  if (key == GLFW_KEY_BACKSPACE) {
    reset_robot();
    return;
  }

  // Joint control: 1/2, 3/4, 5/6, 7/8, 9/0, -/=
  switch (key) {
    case GLFW_KEY_1: joint_angles(0) -= JOINT_STEP; break;
    case GLFW_KEY_2: joint_angles(0) += JOINT_STEP; break;
    case GLFW_KEY_3: joint_angles(1) -= JOINT_STEP; break;
    case GLFW_KEY_4: joint_angles(1) += JOINT_STEP; break;
    case GLFW_KEY_5: joint_angles(2) -= JOINT_STEP; break;
    case GLFW_KEY_6: joint_angles(2) += JOINT_STEP; break;
    case GLFW_KEY_7: joint_angles(3) -= JOINT_STEP; break;
    case GLFW_KEY_8: joint_angles(3) += JOINT_STEP; break;
    case GLFW_KEY_9: joint_angles(4) -= JOINT_STEP; break;
    case GLFW_KEY_0: joint_angles(4) += JOINT_STEP; break;
    case GLFW_KEY_MINUS: joint_angles(5) -= JOINT_STEP; break;
    case GLFW_KEY_EQUAL: joint_angles(5) += JOINT_STEP; break;
  }
}

void mouse_button(GLFWwindow* window, int button, int act, int mods) {
  button_left = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
  button_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
  button_right = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
  glfwGetCursorPos(window, &lastx, &lasty);
}

void mouse_move(GLFWwindow* window, double xpos, double ypos) {
  if (!button_left && !button_middle && !button_right) return;

  double dx = xpos - lastx;
  double dy = ypos - lasty;
  lastx = xpos;
  lasty = ypos;

  int width, height;
  glfwGetWindowSize(window, &width, &height);

  bool mod_shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                    glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

  mjtMouse action;
  if (button_right) {
    action = mod_shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  } else if (button_left) {
    action = mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  } else {
    action = mjMOUSE_ZOOM;
  }

  mjv_moveCamera(model, action, dx/height, dy/height, &scene, &camera);
}

void scroll(GLFWwindow* window, double xoffset, double yoffset) {
  mjv_moveCamera(model, mjMOUSE_ZOOM, 0, -0.05*yoffset, &scene, &camera);
}


/*************************************************************************
*
*                      Initialization Functions
*
*************************************************************************/
void init_simulation(const char* model_path) {
  char error[1000];
  model = mj_loadXML(model_path, nullptr, error, 1000);
  
  if (!model) {
    mju_error("Load model error: %s", error);
  }
  
  data = mj_makeData(model);
}

GLFWwindow* init_visualization() {
  if (!glfwInit()) {
    mju_error("Could not initialize GLFW");
  }

  GLFWwindow* window = glfwCreateWindow(1200, 900, "Robot Arm Demo", nullptr, nullptr);
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  // Initialize visualization structures
  mjv_defaultCamera(&camera);
  mjv_defaultOption(&option);
  mjv_defaultScene(&scene);
  mjr_defaultContext(&context);

  mjv_makeScene(model, &scene, 2000);
  mjr_makeContext(model, &context, mjFONTSCALE_150);

  // Set up callbacks
  glfwSetKeyCallback(window, keyboard);
  glfwSetCursorPosCallback(window, mouse_move);
  glfwSetMouseButtonCallback(window, mouse_button);
  glfwSetScrollCallback(window, scroll);

  return window;
}


/*************************************************************************
*
*                          Main Loop
*
*************************************************************************/
void run_simulation(GLFWwindow* window) {
  std::cout << "Controls:\n";
  std::cout << "  1/2 - Joint 1 (decrease/increase)\n";
  std::cout << "  3/4 - Joint 2\n";
  std::cout << "  5/6 - Joint 3\n";
  std::cout << "  7/8 - Joint 4\n";
  std::cout << "  9/0 - Joint 5\n";
  std::cout << "  -/= - Joint 6\n";
  std::cout << "  Backspace - Reset\n\n";

  while (!glfwWindowShouldClose(window)) {
    // Update robot control
    update_robot_control();

    // Step simulation at 60 fps
    mjtNum simstart = data->time;
    while (data->time - simstart < 1.0 / 60.0) {
      mj_step(model, data);
    }

    // Render
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
    mjv_updateScene(model, data, &option, nullptr, &camera, mjCAT_ALL, &scene);
    mjr_render(viewport, &scene, &context);

    glfwSwapBuffers(window);
    glfwPollEvents();
  }
}

void cleanup() {
  mjv_freeScene(&scene);
  mjr_freeContext(&context);
  mj_deleteData(data);
  mj_deleteModel(model);
  delete robot;
  glfwTerminate();
}


/*************************************************************************
*
*                            Entry Point
*
*************************************************************************/
int main(int argc, char* argv[]) {
  init_simulation("models/mujoco_menagerie/trossen_vx300s/scene.xml");
  init_robot();
  GLFWwindow* window = init_visualization();
  
  run_simulation(window);
  
  cleanup();
  return 0;
}