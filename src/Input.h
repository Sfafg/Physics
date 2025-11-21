#pragma once
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>

class Input
{
  public:
	static GLFWwindow *window;

	static void Init(GLFWwindow *window) { Input::window = window; }

	static glm::dvec2 GetMouseDelta(double sensitivity)
	{
		static glm::dvec2 lastMousePos;
		glm::dvec2 mousePos;
		glfwGetCursorPos(window, &mousePos.x, &mousePos.y);
		auto mouseDelta = (lastMousePos - mousePos) * sensitivity;
		lastMousePos = mousePos;

		return mouseDelta;
	}

	static glm::dvec3 GetMove(double speed)
	{
		if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT)) speed *= 0.2;
		if (glfwGetKey(window, GLFW_KEY_LEFT_CONTROL)) speed *= 6;

		glm::dvec3 m{0, 0, 0};
		if (glfwGetKey(window, GLFW_KEY_Q)) m -= glm::dvec3{0, 0, 1} * speed;

		if (glfwGetKey(window, GLFW_KEY_E)) m += glm::dvec3{0, 0, 1} * speed;

		if (glfwGetKey(window, GLFW_KEY_W)) m += glm::dvec3{0, 1, 0} * speed;

		if (glfwGetKey(window, GLFW_KEY_S)) m -= glm::dvec3{0, 1, 0} * speed;

		if (glfwGetKey(window, GLFW_KEY_D)) m += glm::dvec3{1, 0, 0} * speed;

		if (glfwGetKey(window, GLFW_KEY_A)) m -= glm::dvec3{1, 0, 0} * speed;

		if (glfwGetKey(window, GLFW_KEY_E)) m += glm::dvec3{0, 0, 1} * speed;

		if (glfwGetKey(window, GLFW_KEY_Q)) m -= glm::dvec3{0, 0, 1} * speed;
		return m;
	}
};
inline GLFWwindow *Input::window;
