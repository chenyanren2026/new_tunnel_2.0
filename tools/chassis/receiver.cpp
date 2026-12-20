// Test-only RMCS wiring. No hardware components or motor outputs are instantiated.
#include "autopilot_client/src/component.cpp"
#include "controller/chassis/chassis_controller.cpp"
#include <iostream>
#ifdef XIN_OFFLINE_TEST
#include <bit>
// Both workspaces use namespace autopilot for different wire types.
#define autopilot nav_sender
#include <autopilot_server/include/communication.hpp>
#undef autopilot
#endif

static_assert(sizeof(autopilot::PilotData) == 40);
static_assert(offsetof(autopilot::PilotData, chassis_vel) == 8);
static_assert(offsetof(autopilot::PilotData, pilot_state) == 32);
static_assert(offsetof(autopilot::PilotData, current_nav_mode) == 33);

namespace rmcs_executor {
const char* Component::initializing_component_name = "auto_pilot_component";

class Executor {
public:
    template<class T>
    static T& output(Component& node, const std::string& name) {
        for (auto& port : node.output_list_)
            if (port.name == name && port.type == typeid(T))
                return *static_cast<T*>(port.data_pointer);
        throw std::runtime_error(name);
    }

    template<class T>
    static void bind(Component& node, const std::string& name, T& value) {
        for (auto& port : node.input_list_)
            if (port.name == name && port.type == typeid(T)) {
                *port.pointer_to_data_pointer = &value;
                return;
            }
        throw std::runtime_error(name);
    }

    static void run() {
        autopilot::AutoPilotComponent client;
        Component::initializing_component_name = "chassis_controller";
        rmcs_core::controller::chassis::ChassisController chassis;
        auto& pilot = output<Eigen::Vector4d>(client, "/autopilot/chassis/velocity");
        auto& target = output<rmcs_description::BaseLink::DirectionVector>(
            chassis, "/chassis/control_velocity");
        auto left = rmcs_msgs::Switch::MIDDLE, right = rmcs_msgs::Switch::UP;
        auto keys = rmcs_msgs::Keyboard::zero();
        double yaw = 1.57079632679, error = 0;
        bind(chassis, "/remote/switch/left", left);
        bind(chassis, "/remote/switch/right", right);
        bind(chassis, "/remote/keyboard", keys);
        bind(chassis, "/gimbal/yaw/angle", yaw);
        bind(chassis, "/gimbal/yaw/control_angle_error", error);
        bind(chassis, "/autopilot/chassis/velocity", pilot);
        chassis.before_updating();
#ifdef XIN_OFFLINE_TEST
        auto check = [&](double x, double y, double w, Eigen::Vector3d expected) {
            geometry_msgs::msg::Twist msg;
            msg.linear.x = x;
            msg.linear.y = y;
            msg.angular.z = w;
            auto packet = std::bit_cast<autopilot::PilotData>(nav_sender::makeTunnelPacket(msg));
            if (!packet.pilot_valid || packet.pilot_state != autopilot::PilotDiag::READY
                || packet.current_nav_mode != autopilot::NavMode::UNKNOWN)
                throw std::runtime_error("PilotData ABI mismatch");
            client.pilot_data_callback(packet);
            client.update();
            chassis.update();
            if (!target.vector.isApprox(expected, 1e-10))
                throw std::runtime_error("Unexpected chassis/control_velocity");
        };
        check(0, 0.5, 0, {0, 0.5, 0});
        check(-0.3, -0.4, 0.7, {-0.3, -0.4, 0.7});
        check(0, 0, -0.6, {0, 0, -0.6});
        check(0, 0, 0, {0, 0, 0});
        check(0.4, NAN, 0.3, {0, 0, 0});
        check(3, -4, -2, {0.6, -0.8, -1});
        for (int i = 0; i < 101; ++i) client.update();
        chassis.update();
        if (!pilot.isZero() || !target.vector.isZero())
            throw std::runtime_error("Watchdog did not stop the chassis");
        std::cout << "PASS PilotData -> AutoPilotComponent -> ChassisController" << std::endl;
#else
        std::cout << "ready" << std::endl;
        // State feedback is disabled by the test's very long update interval.
        for (int ticks; std::cin >> ticks && ticks > 0 && ticks <= 110;) {
            for (int i = 0; i < ticks; ++i) {
                client.update();
                chassis.update();
            }
            std::cout << pilot.transpose() << " " << target.vector.transpose() << std::endl;
        }
#endif
    }
};
} // namespace rmcs_executor

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rmcs_executor::Executor::run();
    rclcpp::shutdown();
}
