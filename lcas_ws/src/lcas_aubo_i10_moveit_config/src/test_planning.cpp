#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/robot_state/conversions.h>

#include <fstream>
#include <sstream>
#include <iostream>
#include <stdexcept>
#include <chrono>
#include <cmath>
#include <algorithm>

std::string read_file(const std::string& path)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("Cannot open " + path);

    std::ostringstream stream;
    stream << file.rdbuf();
    return stream.str();
}

void require(bool ok, const std::string& message)
{
    if (!ok)
        throw std::runtime_error(message);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    int status = 0;

    try
    {
        require(args.size() == 3,
                "Usage: test_planning URDF SRDF");

        auto node = std::make_shared<rclcpp::Node>(
            "lcas_planning_test",
            rclcpp::NodeOptions()
                .automatically_declare_parameters_from_overrides(true));

        node->declare_parameter(
            "robot_description", read_file(args[1]));

        node->declare_parameter(
            "robot_description_semantic", read_file(args[2]));

        robot_model_loader::RobotModelLoader loader(
            node, "robot_description", false);

        const auto model = loader.getModel();
        require(bool(model), "Model loading failed");

        const auto* group =
            model->getJointModelGroup("manipulator");

        require(group != nullptr, "Planning group unavailable");

        auto scene =
            std::make_shared<planning_scene::PlanningScene>(model);

        moveit::core::RobotState start(model), goal(model);

        start.setToDefaultValues();
        goal.setToDefaultValues();

        const std::vector<double> qs{0, 0, 0, 0, 0, 0};
        const std::vector<double> qg{0, -0.3, 1, 0.2, 1, 0};

        start.setJointGroupPositions(group, qs);
        goal.setJointGroupPositions(group, qg);

        start.update();
        goal.update();

        require(start.satisfiesBounds(group), "Invalid start bounds");
        require(goal.satisfiesBounds(group), "Invalid goal bounds");
        require(!scene->isStateColliding(start), "Start collision");
        require(!scene->isStateColliding(goal), "Goal collision");

        scene->setCurrentState(start);

        planning_pipeline::PlanningPipeline pipeline(
            model, node, "ompl");

        planning_interface::MotionPlanRequest request;
        planning_interface::MotionPlanResponse response;

        request.group_name = "manipulator";
        request.planner_id = "RRTConnectkConfigDefault";
        request.allowed_planning_time = 5.0;
        request.num_planning_attempts = 1;

        moveit::core::robotStateToRobotStateMsg(
            start, request.start_state);

        request.goal_constraints.push_back(
            kinematic_constraints::constructGoalConstraints(
                goal, group, 1e-4, 1e-4));

        const auto t0 = std::chrono::steady_clock::now();

        require(pipeline.generatePlan(scene, request, response),
                "Planning failed");

        const double ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();

        require(response.error_code_.val == response.error_code_.SUCCESS,
                "Planner returned non-success code");

        require(bool(response.trajectory_), "Empty trajectory");

        const auto& path = *response.trajectory_;
        require(path.getWayPointCount() >= 2,
                "Insufficient waypoints");

        moveit::core::RobotState probe(model);
        const auto& names = group->getVariableNames();

        double length = 0.0;
        std::size_t checked = 0;

        auto validate = [&]()
        {
            probe.update();

            require(probe.satisfiesBounds(group),
                    "Path bounds violation");

            require(!scene->isStateColliding(probe),
                    "Path collision");

            ++checked;
        };

        probe = path.getFirstWayPoint();
        validate();

        for (std::size_t i = 1; i < path.getWayPointCount(); ++i)
        {
            const auto& a = path.getWayPoint(i - 1);
            const auto& b = path.getWayPoint(i);

            double max_delta = 0.0;
            double sum_sq = 0.0;

            for (const auto& name : names)
            {
                const double d =
                    b.getVariablePosition(name) -
                    a.getVariablePosition(name);

                max_delta = std::max(max_delta, std::abs(d));
                sum_sq += d * d;
            }

            length += std::sqrt(sum_sq);

            const int steps = std::max(
                1, int(std::ceil(max_delta / 0.01)));

            for (int k = 1; k <= steps; ++k)
            {
                a.interpolate(b, double(k) / steps, probe);
                validate();
            }
        }

        double start_error = 0.0;
        double goal_error = 0.0;

        for (const auto& name : names)
        {
            start_error = std::max(start_error, std::abs(
                path.getFirstWayPoint().getVariablePosition(name) -
                start.getVariablePosition(name)));

            goal_error = std::max(goal_error, std::abs(
                path.getLastWayPoint().getVariablePosition(name) -
                goal.getVariablePosition(name)));
        }

        require(start_error <= 1e-6, "Start mismatch");
        require(goal_error <= 1.1e-4, "Goal mismatch");

        std::cout << "\n=== OMPL planning regression ===\n";
        std::cout << "Planning time [ms]: " << ms << "\n";
        std::cout << "Waypoints: " << path.getWayPointCount() << "\n";
        std::cout << "Validated states: " << checked << "\n";
        std::cout << "Path length [rad]: " << length << "\n";
        std::cout << "Start error [rad]: " << start_error << "\n";
        std::cout << "Goal error [rad]: " << goal_error << "\n";
        std::cout << "PASS: OMPL geometric path regression\n";
        std::cout << "No robot commands issued.\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << "FAIL: " << e.what() << "\n";
        status = 1;
    }

    rclcpp::shutdown();
    return status;
}
