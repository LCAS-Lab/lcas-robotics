#include <rclcpp/rclcpp.hpp>

#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene/planning_scene.h>

#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>
#include <random>
#include <set>
#include <algorithm>
#include <cmath>
#include <limits>

std::string read_file(const std::string& path)
{
    std::ifstream file(path);

    if (!file)
        throw std::runtime_error("Cannot open: " + path);

    std::ostringstream content;
    content << file.rdbuf();
    return content.str();
}

void require(bool condition, const std::string& message)
{
    if (!condition)
        throw std::runtime_error(message);
}

int inspect(const rclcpp::Node::SharedPtr& node,
            const std::string& urdf,
            const std::string& srdf)
{
    robot_model_loader::RobotModelLoader::Options options(
        read_file(urdf), read_file(srdf));

    options.load_kinematics_solvers_ = false;

    robot_model_loader::RobotModelLoader loader(node, options);

    const auto model = loader.getModel();

    require(static_cast<bool>(model), "Robot model loading failed");
    require(model->getName() == "aubo_robot", "Unexpected robot name");

    std::cout << "\n=== Robot model ===\n";
    std::cout << "Name: " << model->getName() << "\n";
    std::cout << "Frame: " << model->getModelFrame() << "\n";

    const auto* group = model->getJointModelGroup("manipulator");

    require(group != nullptr, "Planning group not found");
    require(group->isChain(), "Planning group is not a chain");

    const std::vector<std::string> expected = {
        "shoulder_joint",
        "upperArm_joint",
        "foreArm_joint",
        "wrist1_joint",
        "wrist2_joint",
        "wrist3_joint"
    };

    require(group->getVariableNames() == expected,
            "Unexpected joint names or ordering");

    std::cout << "\n=== Planning group ===\n";
    std::cout << "Variables: " << group->getVariableCount() << "\n";

    for (const auto& name : group->getVariableNames())
        std::cout << name << "\n";

    std::cout << "\n=== Loaded collision geometry ===\n";

    const std::vector<std::string> collision_links = {
        "base_link", "shoulder_Link", "upperArm_Link",
        "foreArm_Link", "wrist1_Link", "wrist2_Link",
        "wrist3_Link", "ee_link"
    };

    for (const auto& name : collision_links)
    {
        const auto* link = model->getLinkModel(name);

        require(link != nullptr, "Missing link: " + name);
        require(link->getShapes().size() == 1,
                "Unexpected collision geometry: " + name);

        std::cout << name << ": "
                  << link->getShapes().size()
                  << " shape(s)\n";
    }

    planning_scene::PlanningScene scene(model);

    auto& state = scene.getCurrentStateNonConst();
    state.setToDefaultValues();

    std::cout << std::fixed << std::setprecision(6);

    const std::vector<std::pair<std::string, std::vector<double>>> samples = {
        {"all_zero", {0, 0, 0, 0, 0, 0}},
        {"J1_offset", {0.1, 0, 0, 0, 0, 0}},
        {"bent_arm", {0, -0.3, 1.0, 0.2, 1.0, 0}}
    };

    for (const auto& sample : samples)
    {
        state.setJointGroupPositions(group, sample.second);
        state.update();

        std::cout << "\n=== State: " << sample.first << " ===\n";

        require(state.satisfiesBounds(group),
                "Joint bounds violation: " + sample.first);

        const auto& pose = state.getGlobalLinkTransform("ee_link");

        require(pose.matrix().allFinite(), "Nonfinite FK result");

        std::cout << "End-effector transform:\n"
                  << pose.matrix() << "\n";

        collision_detection::CollisionRequest request;
        collision_detection::CollisionResult result;

        request.contacts = true;
        request.max_contacts = 1000;
        request.max_contacts_per_pair = 1;

        scene.checkSelfCollision(request, result, state);

        // Distance-based collision checking used by MoveIt Servo.
        collision_detection::CollisionRequest distance_request;
        distance_request.group_name = "manipulator";
        distance_request.distance = true;
        distance_request.contacts = true;

        collision_detection::CollisionResult self_result;
        collision_detection::CollisionResult world_result;

        state.updateCollisionBodyTransforms();

        scene.getCollisionEnvUnpadded()->checkSelfCollision(
            distance_request, self_result, state,
            scene.getAllowedCollisionMatrix());

        scene.getCollisionEnv()->checkRobotCollision(
            distance_request, world_result, state,
            scene.getAllowedCollisionMatrix());


        collision_detection::DistanceRequest pair_request;
        collision_detection::DistanceResult pair_result;

        pair_request.group_name = "manipulator";
        pair_request.enableGroup(model);
        pair_request.acm = &scene.getAllowedCollisionMatrix();
        pair_request.enable_nearest_points = true;

        scene.getCollisionEnvUnpadded()->distanceSelf(
            pair_request, pair_result, state);

        const auto& closest = pair_result.minimum_distance;

        std::cout << std::setprecision(9)
                  << "Closest pair: "
                  << closest.link_names[0] << " <-> "
                  << closest.link_names[1] << "\n"
                  << "Pair distance [m]: "
                  << closest.distance << "\n"
                  << "Nearest point A: "
                  << closest.nearest_points[0].transpose() << "\n"
                  << "Nearest point B: "
                  << closest.nearest_points[1].transpose() << "\n";

        std::cout << std::setprecision(9)
                  << "Self distance [m]: "
                  << self_result.distance << "\n"
                  << "Self collision: "
                  << self_result.collision << "\n"
                  << "World distance [m]: "
                  << world_result.distance << "\n"
                  << "World collision: "
                  << world_result.collision << "\n"
                  << std::setprecision(6);


        std::cout << "Self-collision: "
                  << (result.collision ? "YES" : "NO") << "\n";

        std::cout << "Contact pairs: "
                  << result.contacts.size() << "\n";

        for (const auto& contact : result.contacts)
        {
            std::cout << "  "
                      << contact.first.first
                      << " <-> "
                      << contact.first.second
                      << "\n";
        }
    }



    // Diagnostic only: isolate the base-shoulder pair.
    collision_detection::AllowedCollisionMatrix pair_acm(
        collision_links, true);

    pair_acm.setEntry(
        "base_link", "shoulder_Link", false);

    collision_detection::DistanceRequest sweep_request;
    sweep_request.group_name = "manipulator";
    sweep_request.enableGroup(model);
    sweep_request.acm = &pair_acm;

    const auto& bounds =
        model->getVariableBounds("shoulder_joint");

    constexpr double pi = 3.141592653589793;

    const double lo = bounds.position_bounded_
        ? bounds.min_position_ : -pi;

    const double hi = bounds.position_bounded_
        ? bounds.max_position_ : pi;

    const int intervals = static_cast<int>(
        std::ceil((hi - lo) / (pi / 360.0)));

    require(intervals > 0 && intervals <= 5000,
            "Unexpected sweep range");

    double min_distance = std::numeric_limits<double>::max();
    double max_distance = 0.0;
    int collision_count = 0;

    for (int i = 0; i <= intervals; ++i)
    {
        const double angle =
            lo + (hi - lo) * i / intervals;

        state.setToDefaultValues();
        state.setVariablePosition("shoulder_joint", angle);
        state.update();
        state.updateCollisionBodyTransforms();

        collision_detection::DistanceResult result;

        scene.getCollisionEnvUnpadded()->distanceSelf(
            sweep_request, result, state);

        const double d = result.minimum_distance.distance;

        require(std::isfinite(d) && d < 1000.0,
                "Invalid pair distance");

        min_distance = std::min(min_distance, d);
        max_distance = std::max(max_distance, d);

        collision_detection::CollisionRequest binary_request;
        binary_request.group_name = "manipulator";

        collision_detection::CollisionResult binary_result;

        scene.getCollisionEnvUnpadded()->checkSelfCollision(
            binary_request, binary_result, state, pair_acm);

        if (result.collision || binary_result.collision)
            ++collision_count;
    }

    std::cout << "\n=== Base-shoulder clearance sweep ===\n"
              << std::setprecision(9)
              << "Joint range [rad]: " << lo
              << " to " << hi << "\n"
              << "Samples: " << intervals + 1 << "\n"
              << "Minimum clearance [m]: "
              << min_distance << "\n"
              << "Maximum clearance [m]: "
              << max_distance << "\n"
              << "Collision samples: "
              << collision_count << "\n";

    {
    // Diagnostic only: isolate the wrist1-wrist2 pair.
    collision_detection::AllowedCollisionMatrix pair_acm(
        collision_links, true);

    pair_acm.setEntry(
        "wrist1_Link", "wrist2_Link", false);

    collision_detection::DistanceRequest sweep_request;
    sweep_request.group_name = "manipulator";
    sweep_request.enableGroup(model);
    sweep_request.acm = &pair_acm;

    const auto& bounds =
        model->getVariableBounds("wrist2_joint");

    constexpr double pi = 3.141592653589793;

    const double lo = bounds.position_bounded_
        ? bounds.min_position_ : -pi;

    const double hi = bounds.position_bounded_
        ? bounds.max_position_ : pi;

    const int intervals = static_cast<int>(
        std::ceil((hi - lo) / (pi / 360.0)));

    require(intervals > 0 && intervals <= 5000,
            "Unexpected sweep range");

    double min_distance = std::numeric_limits<double>::max();
    double max_distance = 0.0;
    int collision_count = 0;

    for (int i = 0; i <= intervals; ++i)
    {
        const double angle =
            lo + (hi - lo) * i / intervals;

        state.setToDefaultValues();
        state.setVariablePosition("wrist2_joint", angle);
        state.update();
        state.updateCollisionBodyTransforms();

        collision_detection::DistanceResult result;

        scene.getCollisionEnvUnpadded()->distanceSelf(
            sweep_request, result, state);

        const double d = result.minimum_distance.distance;

        require(std::isfinite(d) && d < 1000.0,
                "Invalid pair distance");

        min_distance = std::min(min_distance, d);
        max_distance = std::max(max_distance, d);

        collision_detection::CollisionRequest binary_request;
        binary_request.group_name = "manipulator";

        collision_detection::CollisionResult binary_result;

        scene.getCollisionEnvUnpadded()->checkSelfCollision(
            binary_request, binary_result, state, pair_acm);

        if (result.collision || binary_result.collision)
            ++collision_count;
    }

    std::cout << "\n=== Wrist1-wrist2 clearance sweep ===\n"
              << std::setprecision(9)
              << "Joint range [rad]: " << lo
              << " to " << hi << "\n"
              << "Samples: " << intervals + 1 << "\n"
              << "Minimum clearance [m]: "
              << min_distance << "\n"
              << "Maximum clearance [m]: "
              << max_distance << "\n"
              << "Collision samples: "
              << collision_count << "\n";

    }

    // Temporary ACM: exclude only the identified adjacent pair.
    auto candidate_acm = scene.getAllowedCollisionMatrix();

    candidate_acm.setEntry(
        "base_link", "shoulder_Link", true);

    candidate_acm.setEntry(
        "wrist1_Link", "wrist2_Link", true);

    collision_detection::DistanceRequest candidate_request;
    candidate_request.group_name = "manipulator";
    candidate_request.enableGroup(model);
    candidate_request.acm = &candidate_acm;

    std::cout << "\n=== Candidate ACM clearance ===\n";

    for (const auto& sample : samples)
    {
        state.setJointGroupPositions(group, sample.second);
        state.update();
        state.updateCollisionBodyTransforms();

        collision_detection::DistanceResult result;

        scene.getCollisionEnvUnpadded()->distanceSelf(
            candidate_request, result, state);

        const auto& closest = result.minimum_distance;

        std::cout << "State: " << sample.first << "\n"
                  << "Next closest pair: "
                  << closest.link_names[0] << " <-> "
                  << closest.link_names[1] << "\n"
                  << "Next clearance [m]: "
                  << closest.distance << "\n"
                  << "Collision: " << result.collision
                  << "\n";
    }

    std::cout << std::setprecision(6);

    // Deterministic randomized collision-filter regression.
    using Pair = std::pair<std::string, std::string>;
    using Pairs = std::set<Pair>;

    const Pairs excluded = {
        {"ee_link", "wrist3_Link"},
        {"foreArm_Link", "upperArm_Link"},
        {"foreArm_Link", "wrist1_Link"},
        {"shoulder_Link", "upperArm_Link"},
        {"wrist2_Link", "wrist3_Link"}
    };

    const collision_detection::AllowedCollisionMatrix
        raw_acm(collision_links, false);

    const auto& filtered_acm = scene.getAllowedCollisionMatrix();

    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 1000;
    request.max_contacts_per_pair = 1;

    auto collect = [&](const auto& acm)
    {
        collision_detection::CollisionResult result;
        scene.checkSelfCollision(request, result, state, acm);

        Pairs pairs;

        for (const auto& contact : result.contacts)
        {
            auto a = contact.first.first;
            auto b = contact.first.second;

            if (a > b)
                std::swap(a, b);

            pairs.emplace(a, b);
        }

        require(result.collision == !pairs.empty(),
                "Inconsistent collision result");

        return pairs;
    };

    constexpr int N = 1000;
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> dist(
        -3.141592653589793, 3.141592653589793);

    int raw_collision = 0;
    int filtered_collision = 0;
    Pairs observed_pairs;

    std::cout << "\n=== Randomized collision regression ===\n";

    for (int i = 0; i < N; ++i)
    {
        std::vector<double> q(6);

        for (auto& value : q)
            value = dist(rng);

        state.setJointGroupPositions(group, q);
        state.update();

        require(state.satisfiesBounds(group),
                "Sample outside joint bounds");

        const auto raw = collect(raw_acm);
        const auto filtered = collect(filtered_acm);

        const auto candidate = collect(candidate_acm);

        require(candidate == filtered,
                "Candidate ACM changed collision pairs at sample "
                + std::to_string(i));


        auto expected = raw;

        for (const auto& pair : excluded)
            expected.erase(pair);

        require(filtered == expected,
                "Collision filtering mismatch at sample "
                + std::to_string(i));

        if (!raw.empty())
            ++raw_collision;

        if (!filtered.empty())
        {
            ++filtered_collision;

            if (filtered_collision == 1)
            {
                std::cout << "First colliding sample: ";
                for (const auto value : q)
                    std::cout << value << " ";
                std::cout << "\n";
            }

            observed_pairs.insert(
                filtered.begin(), filtered.end());
        }
    }

    std::cout << "Samples: " << N << "\n";
    std::cout << "Raw collision states: "
              << raw_collision << "\n";
    std::cout << "Filtered collision states: "
              << filtered_collision << "\n";
    std::cout << "Filtered collision-free states: "
              << N - filtered_collision << "\n";

    std::cout << "Observed retained collision pairs:\n";

    for (const auto& pair : observed_pairs)
        std::cout << "  " << pair.first
                  << " <-> " << pair.second << "\n";

    require(filtered_collision > 0,
            "No positive collision samples");

    require(filtered_collision < N,
            "No collision-free samples");

    std::cout << "PASS: 1000/1000 pair-set comparisons\n";
    std::cout << "PASS: 1000/1000 candidate ACM comparisons\n";

    std::cout << "PASS: Positive and negative collision samples\n";

    std::cout << "\nPASS: Robot model inspection completed.\n";
    std::cout << "Collision qualification remains pending.\n";

    return 0;
}

int main(int argc, char** argv)
{
    if (argc != 3)
    {
        std::cerr << "Usage: inspect_model URDF SRDF\n";
        return 2;
    }

    rclcpp::init(argc, argv);

    int status = 0;

    try
    {
        auto node = std::make_shared<rclcpp::Node>(
            "lcas_aubo_model_inspector");

        status = inspect(node, argv[1], argv[2]);
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << "\n";
        status = 1;
    }

    rclcpp::shutdown();
    return status;
}
