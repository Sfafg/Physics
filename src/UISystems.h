#pragma once
#include "ColliderManager.h"
#include "Components.h"
#include "imgui/imconfig.h"
#include "imgui/imgui_impl_glfw.h"
#include "imgui/imgui_impl_vulkan.h"
#include "imgui/imgui_internal.h"
#include "vulkan/vulkan.hpp"
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <iostream>
#include <vector>

class UISystem {
    static vg::DescriptorPool descriptorPool;

  public:
    static ImFont *font;
    static void Init(GLFWwindow *window, int imageCount, vg::RenderPass &renderPass) {
        descriptorPool = vg::DescriptorPool(
            1000, {{vg::DescriptorType::Sampler, 1000},
                   {vg::DescriptorType::CombinedImageSampler, 1000},
                   {vg::DescriptorType::SampledImage, 1000},
                   {vg::DescriptorType::StorageImage, 1000},
                   {vg::DescriptorType::UniformTexelBuffer, 1000},
                   {vg::DescriptorType::StorageTexelBuffer, 1000},
                   {vg::DescriptorType::UniformBuffer, 1000},
                   {vg::DescriptorType::StorageBuffer, 1000},
                   {vg::DescriptorType::UniformBufferDynamic, 1000},
                   {vg::DescriptorType::StorageBufferDynamic, 1000},
                   {vg::DescriptorType::InputAttachment, 1000}}
        );

        // Init ImGUI
        vg::PhysicalDeviceHandle physicalDevice = *vg::currentDevice;
        ImGui::CreateContext();
        ImGui::GetIO().IniFilename = nullptr;
        ImGui::GetIO().LogFilename = nullptr;
        ImGui_ImplGlfw_InitForVulkan(window, true);
        ImGui_ImplVulkan_InitInfo info{};
        info.Instance = *(VkInstance *)&(vg::InstanceHandle &)vg::instance;
        info.PhysicalDevice = *(VkPhysicalDevice *)&physicalDevice;
        info.Device = *(VkDevice *)&(vg::DeviceHandle &)*vg::currentDevice;
        info.Queue = *(VkQueue *)&(vg::QueueHandle &)vg::currentDevice->GetQueue(0);
        info.DescriptorPool = *(VkDescriptorPool *)&(vg::DescriptorPoolHandle &)descriptorPool;
        info.RenderPass = *(VkRenderPass *)&(vg::RenderPassHandle &)renderPass;
        info.MinImageCount = 2;
        info.ImageCount = imageCount;
        info.MSAASamples = (VkSampleCountFlagBits)1;

        ImGuiIO &io = ImGui::GetIO();
        font = io.Fonts->AddFontFromFileTTF("resources/LibreBaskerville-Regular.ttf", 24.0f);

        ImGui_ImplVulkan_Init(&info);
        ImGui_ImplVulkan_CreateFontsTexture();
    }

    static void Begin() {
        ImGui_ImplVulkan_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
    }

    static void End(vg::CmdBuffer &cmdBuffer) {
        ImGui::Render();
        ImGui_ImplVulkan_RenderDrawData(ImGui::GetDrawData(), *(VkCommandBuffer *)&(vg::CmdBufferHandle &)cmdBuffer, 0);
    }

    static void Destroy() {
        ImGui_ImplVulkan_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
    }
};
inline vg::DescriptorPool UISystem::descriptorPool;
inline ImFont *UISystem::font;

class SettingsSystem {
  public:
    static int partitioningSchema;
    static int solveIterations;
    static int subStepCount;
    static glm::vec3 gravity;
    static float timeStep;
    static bool stop;
    static bool doAStep;
    static bool settingsChanged;
    static Collider::Type colliderType;
    static glm::vec3 colliderParameters;
    static float mass;
    static glm::vec3 initialVelocity;
    static glm::vec3 initialPosition;
    static float restitution;
    static float staticFriction;
    static float dynamicFriction;
    static bool shouldAddObject;
    static void Run() {
        ImGui::Begin("Ustawienia");
        ImGui::SetWindowPos(ImVec2(100, 50), ImGuiCond_FirstUseEver);
        ImGui::SetWindowSize(ImVec2(600, 460), ImGuiCond_FirstUseEver);
        ImGui::SetWindowFontScale(0.8f);

        const char *partitioningSchemas[] = {"Basic", "Spatial Hashing", "BVH"};
        if (ImGui::BeginCombo("Partitioning schema", partitioningSchemas[partitioningSchema])) {
            for (int i = 0; i < 3; ++i) {
                bool is_selected = (partitioningSchema == i);
                if (ImGui::Selectable(partitioningSchemas[i], is_selected)) partitioningSchema = i;

                if (is_selected) ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }
        int subStepCount_ = subStepCount;
        ImGui::SliderInt("Substeps", &subStepCount, 1, 64);
        ImGui::SliderInt("Solve Iterations", &solveIterations, 1, 16);

        ImGui::SliderFloat3("gravity", &gravity.x, -20, 20, "%.2f");
        ImGui::SliderFloat("timeStep", &timeStep, 0.001, 0.5, "%.3f");
        ImGui::Checkbox("Stop", &stop);

        static bool bReleased = false;
        if (ImGui::Button("Step once")) {
            stop = true;
            if (bReleased) {
                doAStep = true;
                bReleased = false;
            }
        } else bReleased = true;

        const char *colliderNames[] = {"Sphere", "Box", "Cylinder"};

        if (ImGui::BeginCombo("Select Collider Type", colliderNames[(int)colliderType])) {
            for (int i = 0; i < 3; ++i) {
                bool is_selected = ((int)colliderType == i);
                if (ImGui::Selectable(colliderNames[i], is_selected)) colliderType = (Collider::Type)i;

                if (is_selected) ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }
        if (colliderType == Collider::Type::Sphere)
            ImGui::SliderFloat("Radius", &colliderParameters.x, 0.01, 10, "%.2f");
        else if (colliderType == Collider::Type::Box) {
            ImGui::SliderFloat3("size", &colliderParameters.x, 0.01, 10, "%.2f");
        } else if (colliderType == Collider::Type::Cylinder) {
            ImGui::SliderFloat("Radius", &colliderParameters.y, 0.01, 10, "%.2f");
            ImGui::SliderFloat("Height", &colliderParameters.x, 0.01, 10, "%.2f");
        }

        ImGui::SliderFloat3("Initial Velocity", &initialVelocity.x, -10.0, 10, "%.2f");
        ImGui::SliderFloat3("Initial Position", &initialPosition.x, -50.0, 50, "%.2f");
        ImGui::SliderFloat("Mass", &mass, 0.001, 100, "%.2f");
        ImGui::SliderFloat("Restitution", &restitution, 0.0, 1, "%.2f");
        ImGui::SliderFloat("Static Friction", &staticFriction, 0.0, 1, "%.2f");
        ImGui::SliderFloat("Dynamic Friction", &dynamicFriction, 0.0, 1, "%.2f");

        static bool objectButtonReleased = true;
        if (ImGui::Button("Add object")) {
            if (objectButtonReleased) {
                shouldAddObject = true;
                objectButtonReleased = false;
            }
        } else objectButtonReleased = true;

        settingsChanged = subStepCount_ != subStepCount;

        ImGui::End();
    }
};

inline int SettingsSystem::partitioningSchema = 2;
inline int SettingsSystem::solveIterations = 1;
inline int SettingsSystem::subStepCount = 8;
inline glm::vec3 SettingsSystem::gravity = {0, 0, -9.81};
inline float SettingsSystem::timeStep = 1.0 / 30.0;
inline bool SettingsSystem::stop = false;
inline bool SettingsSystem::doAStep = false;
inline bool SettingsSystem::settingsChanged = true;
inline Collider::Type SettingsSystem::colliderType = Collider::Type::Sphere;
inline glm::vec3 SettingsSystem::colliderParameters = glm::vec3(1, 1, 1);
inline float SettingsSystem::mass = 1;
inline glm::vec3 SettingsSystem::initialVelocity = glm::vec3(0, 0, 0);
inline glm::vec3 SettingsSystem::initialPosition = glm::vec3(0, 0, 20);
inline float SettingsSystem::restitution = 0.2;
inline float SettingsSystem::staticFriction = 0.7;
inline float SettingsSystem::dynamicFriction = 0.5;
inline bool SettingsSystem::shouldAddObject = false;
