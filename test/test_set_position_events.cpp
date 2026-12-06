#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "action_msgs/msg/goal_status.hpp"
#include "arm/delta_arm_controller.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

namespace {

using namespace std::chrono_literals;
using SetPosition = arm::action::SetPosition;
using GoalEvent = arm::msg::SetPositionEvent;
using GoalStatus = action_msgs::msg::GoalStatus;
using Client = rclcpp_action::Client<SetPosition>;
using GoalHandle = rclcpp_action::ClientGoalHandle<SetPosition>;

class SetPositionEvents : public testing::Test {
protected:
    void SetUp() override {
        rclcpp::init(0, nullptr);
    }

    void TearDown() override {
        if (server_executor_) {
            server_executor_->cancel();
            server_thread_.join();
        }
        rclcpp::shutdown();
    }

    bool startController(std::vector<double> initial, double speed) {
        rclcpp::NodeOptions options;
        options.arguments({"--ros-args", "-r", "__ns:=/set_position_events_test"});
        options.append_parameter_override("sim.initial_pos", initial);
        options.append_parameter_override("geometry.raw_motor_clamp", false);
        options.append_parameter_override("trajectory.max_speed", speed);
        options.append_parameter_override("reach_timeout", 2.0);
        options.append_parameter_override("feedback_frame", std::string("test_arm_base"));

        controller_ = std::make_shared<DeltaArmRos::DeltaArmControllerNode>(options);
        server_executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
            rclcpp::ExecutorOptions(), 4);
        server_executor_->add_node(controller_);
        server_thread_ = std::thread([this]() { server_executor_->spin(); });

        client_node_ = std::make_shared<rclcpp::Node>("event_client", "/set_position_events_test");
        client_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        client_executor_->add_node(client_node_);
        client_ = rclcpp_action::create_client<SetPosition>(client_node_, "arm/set_pos");
        events_sub_ = client_node_->create_subscription<GoalEvent>(
            "arm/set_pos_events", 100,
            [this](GoalEvent::ConstSharedPtr event) { events_[event->goal_id.uuid].push_back(*event); });

        return client_->wait_for_action_server(5s) &&
               waitFor([this]() { return events_sub_->get_publisher_count() == 1; });
    }

    static SetPosition::Goal goal(double x, double y, double z) {
        SetPosition::Goal request;
        request.target.linear.x = x;
        request.target.linear.y = y;
        request.target.linear.z = z;
        return request;
    }

    GoalHandle::SharedPtr send(const SetPosition::Goal& request) {
        auto response = client_->async_send_goal(request);
        if (client_executor_->spin_until_future_complete(response, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
            return nullptr;
        }
        return response.get();
    }

    void cancel(const GoalHandle::SharedPtr& handle) {
        const auto& goal_events = events_[handle->get_goal_id()];
        ASSERT_TRUE(waitFor([&goal_events]() { return !goal_events.empty(); }));
        auto response = client_->async_cancel_goal(handle);
        ASSERT_EQ(client_executor_->spin_until_future_complete(response, 5s), rclcpp::FutureReturnCode::SUCCESS);
        ASSERT_EQ(response.get()->goals_canceling.size(), 1u);
    }

    void checkLifecycle(const GoalHandle::SharedPtr& handle, const SetPosition::Goal& request,
                        uint8_t action_status, uint8_t result_status, uint8_t reason) {
        ASSERT_NE(handle, nullptr);
        auto response = client_->async_get_result(handle);
        ASSERT_EQ(client_executor_->spin_until_future_complete(response, 5s), rclcpp::FutureReturnCode::SUCCESS);
        const auto result = response.get();
        ASSERT_NE(result.result, nullptr);
        EXPECT_EQ(static_cast<uint8_t>(result.code), action_status);
        EXPECT_EQ(result.result->status, result_status);

        const auto& goal_events = events_[handle->get_goal_id()];
        ASSERT_TRUE(waitFor([&goal_events]() { return goal_events.size() >= 2; }));
        ASSERT_EQ(goal_events.size(), 2u);
        const auto& accepted = goal_events[0];
        const auto& terminal = goal_events[1];

        for (const auto& event : goal_events) {
            EXPECT_EQ(event.goal_id.uuid, handle->get_goal_id());
            EXPECT_DOUBLE_EQ(event.target.x, request.target.linear.x);
            EXPECT_DOUBLE_EQ(event.target.y, request.target.linear.y);
            EXPECT_DOUBLE_EQ(event.target.z, request.target.linear.z);
            EXPECT_EQ(event.frame_id, "test_arm_base");
        }
        EXPECT_EQ(accepted.phase, GoalEvent::PHASE_ACCEPTED);
        EXPECT_EQ(accepted.action_status, GoalStatus::STATUS_ACCEPTED);
        EXPECT_EQ(accepted.result_status, GoalEvent::RESULT_PENDING);
        EXPECT_EQ(accepted.reason, GoalEvent::REASON_NONE);
        EXPECT_EQ(rclcpp::Time(accepted.finished_at).nanoseconds(), 0);
        EXPECT_GT(rclcpp::Time(accepted.accepted_at).nanoseconds(), 0);

        EXPECT_EQ(terminal.phase, GoalEvent::PHASE_TERMINAL);
        EXPECT_EQ(terminal.action_status, action_status);
        EXPECT_EQ(terminal.result_status, result_status);
        EXPECT_EQ(terminal.reason, reason);
        EXPECT_EQ(terminal.accepted_at, accepted.accepted_at);
        EXPECT_GE(rclcpp::Time(terminal.finished_at), rclcpp::Time(terminal.accepted_at));
        if (result_status == SetPosition::Result::STATUS_UNREACHABLE) {
            EXPECT_FALSE(terminal.detail.empty());
        }
    }

private:
    template<typename Ready>
    bool waitFor(Ready ready) {
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while (!ready() && std::chrono::steady_clock::now() < deadline) {
            client_executor_->spin_some();
            std::this_thread::sleep_for(5ms);
        }
        return ready();
    }

    std::shared_ptr<DeltaArmRos::DeltaArmControllerNode> controller_;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> server_executor_;
    std::thread server_thread_;
    rclcpp::Node::SharedPtr client_node_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> client_executor_;
    Client::SharedPtr client_;
    rclcpp::Subscription<GoalEvent>::SharedPtr events_sub_;
    std::map<rclcpp_action::GoalUUID, std::vector<GoalEvent>> events_;
};

TEST_F(SetPositionEvents, ReportsOriginalTargetsAndMatchesOverlappingActionResults) {
    ASSERT_TRUE(startController({0.0, 0.0, -0.30}, 0.01));
    const auto unreachable = goal(1.123456789, -0.023456789, -0.30);
    checkLifecycle(send(unreachable), unreachable, GoalStatus::STATUS_ABORTED,
                   SetPosition::Result::STATUS_UNREACHABLE, GoalEvent::REASON_INITIAL_UNREACHABLE);

    const auto slow = goal(0.04, 0.0, -0.27);
    const auto center = goal(0.0, 0.0, -0.30);
    const auto older = send(slow);
    ASSERT_NE(older, nullptr);
    const auto newer = send(center);
    checkLifecycle(older, slow, GoalStatus::STATUS_ABORTED,
                   SetPosition::Result::STATUS_POS_NOT_REACHED, GoalEvent::REASON_SUPERSEDED);
    checkLifecycle(newer, center, GoalStatus::STATUS_SUCCEEDED,
                   SetPosition::Result::STATUS_OK, GoalEvent::REASON_REACHED);

    const auto canceled = send(slow);
    ASSERT_NE(canceled, nullptr);
    cancel(canceled);
    checkLifecycle(canceled, slow, GoalStatus::STATUS_CANCELED,
                   SetPosition::Result::STATUS_POS_NOT_REACHED, GoalEvent::REASON_CANCELED);
    checkLifecycle(send(slow), slow, GoalStatus::STATUS_ABORTED,
                   SetPosition::Result::STATUS_POS_NOT_REACHED, GoalEvent::REASON_TIMEOUT);
}

TEST_F(SetPositionEvents, DistinguishesUnreachableTrajectoryFromUnreachableGoal) {
    ASSERT_TRUE(startController({0.0, 0.0, -0.24}, 0.4));
    // The endpoint passes IK, but the straight line crosses outside the linkage band.
    const auto target = goal(-0.12, -0.07, -0.25);
    checkLifecycle(send(target), target, GoalStatus::STATUS_ABORTED,
                   SetPosition::Result::STATUS_UNREACHABLE, GoalEvent::REASON_TRAJECTORY_UNREACHABLE);
}

}  // namespace
