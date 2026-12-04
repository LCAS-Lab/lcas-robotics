#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene/planning_scene.h>

#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <random>
#include <chrono>
#include <algorithm>
#include <stdexcept>

std::string read_file(const std::string& path)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("Cannot open: " + path);

    std::ostringstream content;
    content << file.rdbuf();
    return content.str();
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    const auto args = rclcpp::remove_ros_arguments(argc, argv);

    int status = 0;

    try
    {
        if (args.size() != 3)
            throw std::runtime_error("Usage: test_ik URDF SRDF");

        auto node = std::make_shared<rclcpp::Node>(
            "lcas_ik_test",
            rclcpp::NodeOptions()
                .automatically_declare_parameters_from_overrides(true));

        node->declare_parameter("robot_description",
                                read_file(args[1]));
        node->declare_parameter("robot_description_semantic",
                                read_file(args[2]));

        robot_model_loader::RobotModelLoader loader(
            node, "robot_description", true);

        const auto model = loader.getModel();

        if (!model)
            throw std::runtime_error("Robot model loading failed");

        const auto* group =
            model->getJointModelGroup("manipulator");

        if (!group || !group->getSolverInstance())
            throw std::runtime_error("IK solver unavailable");

        planning_scene::PlanningScene scene(model);

        moveit::core::RobotState reference(model);
        moveit::core::RobotState solution(model);

        reference.setToDefaultValues();
        solution.setToDefaultValues();

        std::mt19937 rng(42);

        std::uniform_real_distribution<double> sample(-2.0, 2.0);
        std::uniform_real_distribution<double> perturb(-0.05, 0.05);

        constexpr int N = 50;
        constexpr double timeout = 0.05;
        constexpr double pos_tol = 1e-4;
        constexpr double rot_tol = 1e-4;

        int tested = 0;
        int solved = 0;
        int accurate = 0;
        int colliding = 0;
        int rejected = 0;

        double max_pos = 0.0;
        double max_rot = 0.0;
        double total_ms = 0.0;
        double max_ms = 0.0;

        for (int attempt = 0;
             attempt < 500 && tested < N;
             ++attempt)
        {
            std::vector<double> q(6);

            for (auto& value : q)
                value = sample(rng);

            reference.setJointGroupPositions(group, q);
            reference.update();

            if (!reference.satisfiesBounds(group) ||
                scene.isStateColliding(reference))
            {
                ++rejected;
                continue;
            }

            const Eigen::Isometry3d target =
                reference.getGlobalLinkTransform("ee_link");

            auto seed = q;

            for (auto& value : seed)
                value += perturb(rng);

            solution.setJointGroupPositions(group, seed);
            solution.update();

            ++tested;

            const auto start = std::chrono::steady_clock::now();

            const bool ok = solution.setFromIK(
                group, target, "ee_link", timeout);

            const double ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - start
                ).count();

            total_ms += ms;
            max_ms = std::max(max_ms, ms);

            if (!ok)
                continue;

            ++solved;

            solution.update();

            const Eigen::Isometry3d actual =
                solution.getGlobalLinkTransform("ee_link");

            const double pos_error =
                (actual.translation() -
                 target.translation()).norm();

            const double rot_error =
                Eigen::AngleAxisd(
                    target.linear().transpose() *
                    actual.linear()).angle();

            max_pos = std::max(max_pos, pos_error);
            max_rot = std::max(max_rot, rot_error);

            if (solution.satisfiesBounds(group) &&
                pos_error <= pos_tol &&
                rot_error <= rot_tol)
                ++accurate;

            if (scene.isStateColliding(solution))
                ++colliding;
        }

        std::cout << std::fixed << std::setprecision(9);

        std::cout << "\n=== FK-IK regression ===\n";
        std::cout << "Tested: " << tested << "\n";
        std::cout << "Rejected reference states: "
                  << rejected << "\n";
        std::cout << "IK solved: " << solved << "\n";
        std::cout << "Accurate and in bounds: "
                  << accurate << "\n";
        std::cout << "Colliding IK solutions: "
                  << colliding << "\n";
        std::cout << "Max position error [m]: "
                  << max_pos << "\n";
        std::cout << "Max orientation error [rad]: "
                  << max_rot << "\n";

        if (tested > 0)
            std::cout << "Mean IK time [ms]: "
                      << total_ms / tested << "\n";

        std::cout << "Max IK time [ms]: "
                  << max_ms << "\n";

        if (tested != N || accurate < 48 || accurate != solved)
            throw std::runtime_error(
                "Initial IK regression criteria not met");

        std::cout << "PASS: Local FK-IK consistency regression\n";
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << "\n";
        status = 1;
    }

    rclcpp::shutdown();
    return status;
}
