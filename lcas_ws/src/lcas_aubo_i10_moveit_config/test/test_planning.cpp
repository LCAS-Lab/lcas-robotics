#include <iomanip>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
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

        bool retime = false;
        node->get_parameter_or("retime", retime, false);

        if (retime)
        {
            constexpr double velocity_scale = 0.2;
            constexpr double acceleration_scale = 0.2;

            // Verify that YAML limits reached the RobotModel.
            for (const auto& name : names)
            {
                const auto& bounds = model->getVariableBounds(name);

                require(bounds.velocity_bounded_,
                        "Missing velocity limit: " + name);

                require(bounds.acceleration_bounded_,
                        "Missing acceleration limit: " + name);

                require(std::abs(bounds.max_velocity_ - 0.5) < 1e-9,
                        "Incorrect velocity limit: " + name);

                require(std::abs(bounds.max_acceleration_ - 1.0) < 1e-9,
                        "Incorrect acceleration limit: " + name);
            }

            auto& timed = *response.trajectory_;

            // Path tolerance [rad], resample dt [s],
            // minimum angle change [rad].
            trajectory_processing::TimeOptimalTrajectoryGeneration
                totg(0.001, 0.05, 0.0001);

            const auto t1 = std::chrono::steady_clock::now();

            require(
                totg.computeTimeStamps(
                    timed, velocity_scale, acceleration_scale),
                "TOTG failed");

            const double retime_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t1
                ).count();

            require(timed.getWayPointCount() >= 2,
                    "Insufficient timed waypoints");

            double prev_time = -1.0;
            double peak_velocity = 0.0;
            double peak_acceleration = 0.0;
            std::size_t checked_before = checked;

            for (std::size_t i = 0;
                 i < timed.getWayPointCount(); ++i)
            {
                const auto& waypoint = timed.getWayPoint(i);

                const double t =
                    timed.getWayPointDurationFromStart(i);

                require(std::isfinite(t), "Nonfinite timestamp");
                require(t > prev_time, "Nonmonotonic timestamp");

                if (i == 0)
                    require(std::abs(t) < 1e-9,
                            "Initial timestamp is not zero");

                prev_time = t;

                require(waypoint.hasVelocities(),
                        "Missing trajectory velocities");

                require(waypoint.hasAccelerations(),
                        "Missing trajectory accelerations");

                for (const auto& name : names)
                {
                    const double v = std::abs(
                        waypoint.getVariableVelocity(name));

                    const double a = std::abs(
                        waypoint.getVariableAcceleration(name));

                    require(std::isfinite(v) && std::isfinite(a),
                            "Nonfinite trajectory derivative");

                    peak_velocity = std::max(peak_velocity, v);
                    peak_acceleration = std::max(peak_acceleration, a);

                    require(v <= 0.1 + 1e-6,
                            "Velocity limit exceeded: " + name);

                    require(a <= 0.2 + 1e-6,
                            "Acceleration limit exceeded: " + name);
                }

                probe = waypoint;
                validate();

                if (i > 0)
                {
                    const auto& previous = timed.getWayPoint(i - 1);

                    double delta = 0.0;

                    for (const auto& name : names)
                        delta = std::max(delta, std::abs(
                            waypoint.getVariablePosition(name) -
                            previous.getVariablePosition(name)));

                    const int steps = std::max(
                        1, int(std::ceil(delta / 0.01)));

                    for (int k = 1; k < steps; ++k)
                    {
                        previous.interpolate(
                            waypoint, double(k) / steps, probe);

                        validate();
                    }
                }
            }

            for (const auto& name : names)
            {
                require(std::abs(
                    timed.getFirstWayPoint().getVariablePosition(name) -
                    start.getVariablePosition(name)) <= 1e-6,
                    "Retimed start mismatch");

                require(std::abs(
                    timed.getLastWayPoint().getVariablePosition(name) -
                    goal.getVariablePosition(name)) <= 1.1e-4,
                    "Retimed goal mismatch");

                require(std::abs(
                    timed.getFirstWayPoint().getVariableVelocity(name))
                    <= 1e-6, "Nonzero initial velocity");

                require(std::abs(
                    timed.getLastWayPoint().getVariableVelocity(name))
                    <= 1e-6, "Nonzero final velocity");
            }

            std::cout << "\n=== TOTG trajectory regression ===\n";
            std::cout << "Retiming computation [ms]: "
                      << retime_ms << "\n";
            std::cout << "Trajectory duration [s]: "
                      << prev_time << "\n";
            std::cout << "Timed waypoints: "
                      << timed.getWayPointCount() << "\n";
            std::cout << "Validated retimed states: "
                      << checked - checked_before << "\n";
            std::cout << "Peak velocity [rad/s]: "
                      << peak_velocity << "\n";
            std::cout << "Peak acceleration [rad/s^2]: "
                      << peak_acceleration << "\n";
            std::cout << "PASS: TOTG trajectory regression\n";

            std::string csv_path;
            node->get_parameter_or(
                "trajectory_csv", csv_path, std::string(""));

            if (!csv_path.empty())
            {
                std::ofstream csv(csv_path);

                require(bool(csv), "Cannot open trajectory CSV");

                csv << std::setprecision(17);
                csv << "t_s";

                for (const auto& prefix : {"q_", "qd_", "qdd_"})
                    for (const auto& name : names)
                        csv << "," << prefix << name;

                csv << "\n";

                for (std::size_t i = 0;
                     i < timed.getWayPointCount(); ++i)
                {
                    const auto& wp = timed.getWayPoint(i);

                    csv << timed.getWayPointDurationFromStart(i);

                    for (const auto& name : names)
                        csv << "," << wp.getVariablePosition(name);

                    for (const auto& name : names)
                        csv << "," << wp.getVariableVelocity(name);

                    for (const auto& name : names)
                        csv << "," << wp.getVariableAcceleration(name);

                    csv << "\n";
                }

                csv.close();
                require(bool(csv), "CSV write failed");

                std::cout << "PASS: Trajectory exported to "
                          << csv_path << "\n";
            }


        }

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
