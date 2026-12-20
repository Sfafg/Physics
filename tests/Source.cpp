#include "glm/fwd.hpp"
#define GLM_FORCE_RADIANS
#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#define GLFW_INCLUDE_NONE
#include "Input.h"
#include "ObjLoader.h"
#include "Physics.h"
#include "Renderer.h"
#include "UISystems.h"
#include "VG/VG.h"
#include <GLFW/glfw3.h>
#include <cmath>
#include <csignal>
#include <float.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <iostream>
#include <math.h>
#include <fenv.h>
#include <chrono>

extern "C" {
typedef struct VkInstance_T *VkInstance;
typedef struct VkSurfaceKHR_T *VkSurfaceKHR;
int glfwCreateWindowSurface(VkInstance instance, GLFWwindow *window, const void *allocator, VkSurfaceKHR *surface);
}

void signalHandler(int signum) { std::cerr << "Floating-point exception (" << signum << ") caught!" << std::endl; }

void enableFPE() { feenableexcept(FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW); }

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace ECS;
using namespace vg;

float Random(float min, float max) { return rand() / float(RAND_MAX) * (max - min) + min; }
dvec3 Random3(float min, float max) { return dvec3(Random(min, max), Random(min, max), Random(min, max)); }

void AddRandomObject(std::vector<Entity> &e) {
    int type = rand() % 3;
    dvec3 pos = Random3(5, 100);
    pos.x -= 50;
    pos.y -= 50;
    dvec3 scale = Random3(0.8, 1.2);
    dvec3 velocity = Random3(-1, 1);
    double mass = Random(0.3, 1.2);
    double rest = Random(0.1, 0.4);
    double dF = 0.3;
    double sF = 0.4;
    if (type == 0) {
        e.push_back(
            Entity::AddEntity(
                Transform(pos, {scale.x, scale.x, scale.x}), Collider({scale.x}),
                RigidBody(velocity, {0, 0, 0}, {0, 0, 0}, mass, glm::dmat3(2.0 / 5.0), rest, sF, dF),
                MeshArray(0, rand() % 3, type)
            )
        );
    }
    if (type == 1) {
        e.push_back(
            Entity::AddEntity(
                Transform(pos, scale), Collider(scale),
                RigidBody(
                    velocity, {0, 0, 0}, {0, 0, 0}, mass,
                    glm::dmat3(
                        (1.0 / 12.0) * (scale.y * scale.y * 4.0 + scale.z * scale.z * 4.0), 0.0, 0.0, 0.0,
                        (1.0 / 12.0) * (scale.x * scale.x * 4.0 + scale.z * scale.z * 4.0), 0.0, 0.0, 0.0,
                        (1.0 / 12.0) * (scale.x * scale.x * 4.0 + scale.y * scale.y * 4.0)
                    ),
                    rest, sF, dF
                ),
                MeshArray(0, rand() % 3, type)
            )
        );
    }
    if (type == 2) {
        e.push_back(
            Entity::AddEntity(
                Transform(pos, {scale.y, scale.y, scale.x}), Collider(scale.x, scale.y),
                RigidBody(
                    velocity, {0, 0, 0}, {0, 0, 0}, mass,
                    glm::dmat3(
                        (1.0 / 2.0) * scale.y * scale.y * 4, 0.0, 0.0, 0.0,
                        (1.0 / 12.0) * (3.0 * scale.y * scale.y * 4 + scale.x * scale.x * 4), 0.0, 0.0, 0.0,
                        (1.0 / 12.0) * (3.0 * scale.y * scale.y * 4 + scale.x * scale.x * 4)
                    ),
                    rest, sF, dF
                ),
                MeshArray(0, rand() % 3, type)
            )
        );
    }
    const auto &b = e.back().GetComponent<Collider>();
    for (int i = 0; i < 10; i++) {
        bool colliding = false;
        for (const auto &a : ColliderManager::components)
            if (&a != &b && ColliderManager::AreColliding(a, b)) {
                e.back().GetComponent<Transform>().position.z += rand() / double(RAND_MAX) * 5 + 3;
                colliding = true;
                break;
            }
        if (!colliding) break;
    }
}

int main() {
    srand(0);
    glfwInit();
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    /* glfwWindowHint(GLFW_DECORATED, GLFW_FALSE); */
    glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
    glfwWindowHint(GLFW_CURSOR_HIDDEN, GLFW_TRUE);
    GLFWwindow *window = glfwCreateWindow(1920, 1080, "Physics", nullptr, nullptr);

    int w, h;
    glfwGetFramebufferSize(window, &w, &h);

    uint32_t glfwExtensionCount = 0;
    const char **glfwExtensions = glfwGetRequiredInstanceExtensions(&glfwExtensionCount);
    std::vector<const char *> extensions(glfwExtensions, glfwExtensions + glfwExtensionCount);
    extensions.push_back("VK_KHR_get_physical_device_properties2");
    vg::instance = new Instance(
        extensions,
        [](MessageSeverity severity, const char *message) {
            if (severity < MessageSeverity::Warning)
                ;
            std::cout << message << '\n' << '\n';
        },
        false
    );

    vg::SurfaceHandle windowSurface;
    glfwCreateWindowSurface(*(VkInstance *)vg::instance, (GLFWwindow *)window, nullptr, (VkSurfaceKHR *)&windowSurface);

    DeviceFeatures deviceFeatures(
        {Feature::LogicOp, Feature::SampleRateShading, Feature::FillModeNonSolid, Feature::MultiDrawIndirect}
    );
    Queue generalQueue({QueueType::General}, 1.0f);
    Device rendererDevice(
        {&generalQueue}, {"VK_KHR_swapchain", "VK_EXT_sampler_filter_minmax"}, deviceFeatures, windowSurface,
        [](auto id, auto supportedQueues, auto supportedExtensions, auto type, DeviceLimits limits,
           DeviceFeatures features) { return (type == DeviceType::Dedicated); }
    );
    vg::currentDevice = &rendererDevice;

    Shader fragmentShader(ShaderStage::Fragment, "resources/shaders/shader.frag.spv");
    Shader vertexShader(ShaderStage::Vertex, "resources/shaders/shader.vert.spv");
    Renderer::materials.emplace_back(Material(
        std::vector<vg::Shader *>{&vertexShader, &fragmentShader}, vg::InputAssembly(vg::Primitive::Triangles, false),
        vg::Rasterizer(false, false, vg::PolygonMode::Fill, vg::CullMode::Back, vg::FrontFace::Clockwise),
        vg::Multisampling(1, false), vg::DepthStencil(true, true, vg::CompareOp::Less),
        vg::ColorBlending(true, vg::LogicOp::Copy, {0, 0, 0, 0}, {vg::ColorBlend()}),
        {vg::DynamicState::Viewport, vg::DynamicState::Scissor}
    ));

    Renderer::materials[0].AddVariant(VariantData{1.0f, 0.45f, 0.0f});
    Renderer::materials[0].AddVariant(VariantData{0.0f, 1.0f, 0.2f});
    Renderer::materials[0].AddVariant(VariantData{0.0f, 0.0f, 1.0f});
    Renderer::materials[0].AddVariant(VariantData{0.8f, 0.9f, 1.0f});
    Renderer::materials[0].AddVariant(VariantData{1.0f, 0.2f, 0.1f});
    Renderer::materials[0].AddVariant(VariantData{0.3f, 1.0f, 0.5f});
    Renderer::materials[0].AddVariant(VariantData{0.4f, 0.3f, 0.2f});
    Renderer::materials[0].AddVariant(VariantData{0.3f, 0.25f, 0.22f});
    Renderer::materials[0].AddVariant(VariantData{1.0f, 1.0f, 0.0f});

    Renderer::Init(window, windowSurface, w, h);
    {
        {
            auto [vertices, normals, triangles] = LoadMesh("resources/Sphere.obj");
            std::vector<glm::vec2> uvs(vertices.size());
            Renderer::renderSystem[0].AddMesh(triangles, vertices, normals, uvs);
        }
        {
            auto [vertices, normals, triangles] = LoadMesh("resources/Box.obj");
            std::vector<glm::vec2> uvs(vertices.size());
            Renderer::renderSystem[0].AddMesh(triangles, vertices, normals, uvs);
        }
        {
            auto [vertices, normals, triangles] = LoadMesh("resources/Cylinder.obj");
            std::vector<glm::vec2> uvs(vertices.size());
            Renderer::renderSystem[0].AddMesh(triangles, vertices, normals, uvs);
        }
    }

    Renderer::renderSystem[0].ReserveRenderObjects(1024 * 8);
    std::vector<Entity> rigidBodies;
    rigidBodies.reserve(1024 * 8);

    rigidBodies.push_back(
        Entity::AddEntity(
            Transform({0, 0, 0}, {50, 50, 1}), Collider({50, 50, 1}),
            RigidBody(
                {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, std::numeric_limits<double>::infinity(),
                glm::mat3(std::numeric_limits<double>::infinity()), 0, 1, 0
            ),
            MeshArray(0, 0, 1)
        )
    );

    rigidBodies.push_back(
        Entity::AddEntity(
            Transform({0, 50, 5}, {80, 30, 1}, glm::angleAxis(glm::radians(10.0), glm::dvec3{1, 0, 0})),
            Collider({80, 30, 1}),
            RigidBody(
                {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, std::numeric_limits<double>::infinity(),
                glm::mat3(std::numeric_limits<double>::infinity()), 1, 0.1
            ),
            MeshArray(0, 0, 1)
        )
    );

    rigidBodies.push_back(
        Entity::AddEntity(
            Transform({0, -50, 5}, {80, 30, 1}, glm::angleAxis(glm::radians(-10.0), glm::dvec3{1, 0, 0})),
            Collider({80, 30, 1}),
            RigidBody(
                {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, std::numeric_limits<double>::infinity(),
                glm::mat3(std::numeric_limits<double>::infinity()), 1, 0.1
            ),
            MeshArray(0, 0, 1)
        )
    );
    rigidBodies.push_back(
        Entity::AddEntity(
            Transform({50, 0, 5}, {30, 80, 1}, glm::angleAxis(glm::radians(10.0), glm::dvec3{0, -1, 0})),
            Collider({30, 80, 1}),
            RigidBody(
                {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, std::numeric_limits<double>::infinity(),
                glm::mat3(std::numeric_limits<double>::infinity()), 1, 1
            ),
            MeshArray(0, 0, 1)
        )
    );

    rigidBodies.push_back(
        Entity::AddEntity(
            Transform({-50, 0, 5}, {30, 80, 1}, glm::angleAxis(glm::radians(-10.0), glm::dvec3{0, -1, 0})),
            Collider({30, 80, 1}),
            RigidBody(
                {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, std::numeric_limits<double>::infinity(),
                glm::mat3(std::numeric_limits<double>::infinity()), 1, 0.1
            ),
            MeshArray(0, 0, 1)
        )
    );

    SettingsSystem::subStepCount = 8;
    SettingsSystem::stop = 0;

    /* srand(0); */
    /* for (int i = 0; i < 100; i++) { */
    /*     for (int j = 0; j < 10; j++) AddRandomObject(rigidBodies); */
    /*  */
    /*     auto start = high_resolution_clock::now(); */
    /*     for (int j = 0; j < 100; j++) Physics::Update(); */
    /*     auto end = high_resolutin_clock::now(); */
    /*  */
    /*     std::cout << duration_cast<microseconds>(end - start).count() / 1000.0 << '\n'; */
    /* } */

    // float size = 0.15;
    // int rows = 10;
    // int count = 0;
    // for (int i = 0; i < rows * rows * rows; i++) {
    //     float x = i % rows;
    //     float y = (i / rows) % rows;
    //     float z = (i / rows / rows) % rows;

    //     if (x > 0 && x < rows - 1 && y > 0 && y < rows - 1 && z > 0 && z < rows - 1) continue;
    //     count++;
    //     x *= size * 3.1;
    //     y *= size * 3.1;
    //     z *= size * 3.1;
    //     rigidBodies.push_back(
    //         Entity::AddEntity(
    //             Transform({x, y, z + 3}, {size, size, size}), Collider(size), Particle({0, 0, 0}, 0.03),
    //             MeshArray(0, 2, 0)
    //         )
    //     );
    // }

    // for (int i = 0; i < count; i++) {
    //     for (int j = 0; j < count; j++) {
    //         if (i == j) continue;
    //         auto &a = rigidBodies[rigidBodies.size() - j - 1];
    //         auto &b = rigidBodies[rigidBodies.size() - i - 1];
    //         auto d = glm::distance(a.GetComponent<Transform>().position, b.GetComponent<Transform>().position);
    //         if (0.8 < d && d < 5.9) continue;
    //         ParticlePhysics::distConstraints.push_back(
    //             DistanceConstraint(&a.GetComponent<Particle>(), &b.GetComponent<Particle>(), 0.41)
    //         );
    //     }
    // }
    UISystem::Init(window, 2, GPUDrivenRendererSystem::renderPass);

    Transform cameraTransform(
        {0, -30, 12}, {1.0, 1.0, 1.0}, glm::angleAxis(glm::radians(-0.0), glm::dvec3{1.0, 0.0, 0.0})
    );
    static float fov = 60;
    glfwSetScrollCallback(window, [](GLFWwindow *window, double scrollx, double scrolly) {
        fov = fov - pow(scrolly, 3);
        if (fov < 0) fov = 1;
        if (fov > 180) fov = 179;
    });
    glm::dvec2 lastMousePos;
    glfwGetCursorPos(window, &lastMousePos.x, &lastMousePos.y);
    int frame = 0;
    Input::Init(window);
    std::signal(SIGFPE, signalHandler);
    enableFPE();

    const double fpsLimit = 1.0 / 30.0;
    auto lastUpdateTime = std::chrono::high_resolution_clock::now();

    while (!glfwWindowShouldClose(window)) {
        auto start = std::chrono::high_resolution_clock::now();
        double deltaTime = std::chrono::duration<double>(start - lastUpdateTime).count();
        lastUpdateTime = start;

        glfwPollEvents();
        if (glfwGetKey(window, GLFW_KEY_ESCAPE)) glfwSetWindowShouldClose(window, true);

        if (!ImGui::GetIO().WantCaptureMouse && glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_1)) {
            auto mouseDelta = Input::GetMouseDelta(0.00006 * fov);
            auto rotation = glm::rotate(cameraTransform.rotation, mouseDelta.x, {0, 0, 1});
            cameraTransform.rotation = glm::rotate(rotation, mouseDelta.y, {1, 0, 0});
        }
        Input::GetMouseDelta(1);

        glm::dvec3 move = cameraTransform.rotation * Input::GetMove(0.06);
        cameraTransform.position += move;

        if (!SettingsSystem::stop || SettingsSystem::doAStep) {
            SettingsSystem::doAStep = false;
            Physics::subStepCount = SettingsSystem::subStepCount;
            Physics::gravity = SettingsSystem::gravity;
            if (SettingsSystem::timeStep < 0.001) SettingsSystem::timeStep = 0.001;
            Physics::deltaT = SettingsSystem::timeStep;
            Physics::Update();

            if ((glfwGetKey(window, GLFW_KEY_SPACE) && frame % 20 == 0) || SettingsSystem::shouldAddObject) {
                SettingsSystem::shouldAddObject = false;
                int type = (int)SettingsSystem::colliderType;
                dvec3 pos = SettingsSystem::initialPosition;
                dvec3 scale = SettingsSystem::colliderParameters;
                dvec3 velocity = SettingsSystem::initialVelocity;
                double mass = SettingsSystem::mass;
                double rest = SettingsSystem::restitution;
                double dF = SettingsSystem::dynamicFriction;
                double sF = SettingsSystem::staticFriction;
                if (type == 0) {
                    rigidBodies.push_back(
                        Entity::AddEntity(
                            Transform(pos, {scale.x, scale.x, scale.x}), Collider({scale.x}),
                            RigidBody(velocity, {0, 0, 0}, {0, 0, 0}, mass, glm::dmat3(2.0 / 5.0), rest, sF, dF),
                            MeshArray(0, rand() % 3, type)
                        )
                    );
                }
                if (type == 1) {
                    rigidBodies.push_back(
                        Entity::AddEntity(
                            Transform(pos, scale), Collider(scale),
                            RigidBody(
                                velocity, {0, 0, 0}, {0, 0, 0}, mass,
                                glm::dmat3(
                                    (1.0 / 12.0) * (scale.y * scale.y * 4.0 + scale.z * scale.z * 4.0), 0.0, 0.0, 0.0,
                                    (1.0 / 12.0) * (scale.x * scale.x * 4.0 + scale.z * scale.z * 4.0), 0.0, 0.0, 0.0,
                                    (1.0 / 12.0) * (scale.x * scale.x * 4.0 + scale.y * scale.y * 4.0)
                                ),
                                rest, sF, dF
                            ),
                            MeshArray(0, rand() % 3, type)
                        )
                    );
                }
                if (type == 2) {
                    rigidBodies.push_back(
                        Entity::AddEntity(
                            Transform(pos, {scale.y, scale.y, scale.x}), Collider(scale.x, scale.y),
                            RigidBody(
                                velocity, {0, 0, 0}, {0, 0, 0}, mass,
                                glm::dmat3(
                                    (1.0 / 2.0) * scale.y * scale.y * 4, 0.0, 0.0, 0.0,
                                    (1.0 / 12.0) * (3.0 * scale.y * scale.y * 4 + scale.x * scale.x * 4), 0.0, 0.0, 0.0,
                                    (1.0 / 12.0) * (3.0 * scale.y * scale.y * 4 + scale.x * scale.x * 4)
                                ),
                                rest, sF, dF
                            ),
                            MeshArray(0, rand() % 3, type)
                        )
                    );
                }
                const auto &b = rigidBodies.back().GetComponent<Collider>();
                for (int i = 0; i < 40; i++) {
                    bool colliding = false;
                    for (const auto &a : ColliderManager::components)
                        if (&a != &b && ColliderManager::AreColliding(a, b)) {
                            rigidBodies.back().GetComponent<Transform>().position.z +=
                                rand() / double(RAND_MAX) * 7 + 5;
                            colliding = true;
                            break;
                        }
                    if (!colliding) break;
                }
            }
        }
        int w, h;
        glfwGetWindowSize(window, &w, &h);

        Renderer::DrawFrame(cameraTransform, glm::radians(fov));
        UISystem::Begin();
        SettingsSystem::Run();
        UISystem::End(Renderer::GetCurrentCmdBuffer());
        Renderer::Present(generalQueue);
        frame++;
        auto elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - start).count();
        if (elapsed < fpsLimit) { std::this_thread::sleep_for(std::chrono::duration<double>(fpsLimit - elapsed)); }
    }
    UISystem::Destroy();
    Renderer::Destroy();
    glfwTerminate();
}
