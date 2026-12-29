#include "arm_sim/viewer.hpp"

#include <GLFW/glfw3.h>

#include <stdexcept>

namespace arm_sim {
namespace {

struct View {
  const mjModel* model = nullptr;
  mjvScene scene;
  mjvCamera camera;
  double last_x = 0;
  double last_y = 0;
};

void on_mouse(GLFWwindow* window, double x, double y) {
  auto* view = static_cast<View*>(glfwGetWindowUserPointer(window));
  int height = 1;
  glfwGetWindowSize(window, nullptr, &height);
  const double dx = (x - view->last_x) / height;
  const double dy = (y - view->last_y) / height;
  view->last_x = x;
  view->last_y = y;
  if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
    mjv_moveCamera(view->model, mjMOUSE_ROTATE_V, dx, dy, &view->camera);
  }
}

void on_scroll(GLFWwindow* window, double, double amount) {
  auto* view = static_cast<View*>(glfwGetWindowUserPointer(window));
  mjv_moveCamera(view->model, mjMOUSE_ZOOM, 0, -0.05 * amount, &view->camera);
}

}  // namespace

void show(const Arm& arm, std::mutex& mutex, const std::atomic<bool>& running) {
  if (glfwInit() == 0) throw std::runtime_error("Cannot open a window. Run without --view.");
  GLFWwindow* window = glfwCreateWindow(1200, 800, "Simulated arm", nullptr, nullptr);
  if (window == nullptr) {
    glfwTerminate();
    throw std::runtime_error("Cannot open a window. Run without --view.");
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  const mjModel* model = arm.model();
  const DataPtr copy(mj_makeData(model));
  View view;
  view.model = model;
  mjvOption option;
  mjrContext context;
  mjv_defaultOption(&option);
  mjv_defaultFreeCamera(model, &view.camera);
  mjv_defaultScene(&view.scene);
  mjr_defaultContext(&context);
  mjv_makeScene(model, &view.scene, 1000);
  mjr_makeContext(model, &context, mjFONTSCALE_150);

  glfwSetWindowUserPointer(window, &view);
  glfwSetCursorPosCallback(window, on_mouse);
  glfwSetScrollCallback(window, on_scroll);

  while (running && glfwWindowShouldClose(window) == 0) {
    {
      // Copy only the positions, so that the arm is held up as briefly as possible.
      const std::lock_guard<std::mutex> lock(mutex);
      mju_copy(copy->qpos, arm.data()->qpos, static_cast<int>(model->nq));
    }
    mj_kinematics(model, copy.get());
    mj_comPos(model, copy.get());
    mj_camlight(model, copy.get());

    mjrRect area = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &area.width, &area.height);
    mjv_updateScene(model, copy.get(), &option, nullptr, &view.camera, mjCAT_ALL, &view.scene);
    mjr_render(area, &view.scene, &context);
    glfwSwapBuffers(window);
    glfwPollEvents();
  }

  mjr_freeContext(&context);
  mjv_freeScene(&view.scene);
  glfwDestroyWindow(window);
  glfwTerminate();
}

}  // namespace arm_sim
