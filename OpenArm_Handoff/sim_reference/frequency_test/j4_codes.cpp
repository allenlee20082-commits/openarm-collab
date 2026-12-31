// Pure in-memory conversion of recorded joint angles. No CAN interface or socket.
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <cmath>
#include <iostream>

int main() {
    using namespace openarm::damiao_motor;
    const Motor j4(MotorType::DM4340, 0x04, 0x14);
    const double pmax = Motor::get_limit_param(j4.get_motor_type()).pMax;
    if (pmax != 12.5) return 1;
    // Read the original gains from the offline audit. Only inspect p_des.
    double kp, kd, degrees;
    if (!(std::cin >> kp >> kd)) return 2;
    while (std::cin >> degrees) {
        const double radians = degrees * std::acos(-1.) / 180.;
        if (!std::isfinite(radians) || std::abs(radians) > pmax) return 3;
        const auto data = CanPacketEncoder::create_mit_control_command(
            j4, {kp, kd, radians, 0., 0.}).data;
        if (data.size() != 8) return 4;
        std::cout << ((data[0] << 8) | data[1]) << '\n';
    }
    return std::cin.eof() ? 0 : 5;
}
