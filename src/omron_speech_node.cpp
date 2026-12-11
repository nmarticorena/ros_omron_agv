#include <ArNetworking/ArNetworking.h>
#include <Aria/Aria.h>

#include <exception>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

namespace {

class SpeechNode final : public rclcpp::Node {
public:
    SpeechNode() : Node("speech") {
        const auto host = declare_parameter<std::string>("host", "10.10.10.10");
        const auto port = declare_parameter<std::string>("port", "7272");
        const auto user = declare_parameter<std::string>("user", "steve");

        client_.enforceProtocolVersion("5MTX");
        ArArgumentBuilder args;
        args.addPlain("-host");
        args.addPlain(host.c_str());
        args.addPlain("-p");
        args.addPlain(port.c_str());
        args.addPlain("-u");
        args.addPlain(user.c_str());
        args.addPlain("-np");
        ArClientSimpleConnector connector(&args);
        connector.parseArgs();
        if (!connector.connectClient(&client_)) {
            throw std::runtime_error("Could not connect to Omron at " + host + ":" + port);
        }
        RCLCPP_INFO(get_logger(), "Connected to Omron at %s:%s", host.c_str(), port.c_str());

        say_sub_ = create_subscription<std_msgs::msg::String>(
            "/omron/say", 10, [this](const std_msgs::msg::String &msg) { onSay(msg); });
        volume_sub_ = create_subscription<std_msgs::msg::Int32>(
            "/omron/set_volume", 10, [this](const std_msgs::msg::Int32 &msg) { onVolume(msg); });

        client_.runAsync();
    }

    ~SpeechNode() override {
        client_.stopRunning();
        client_.join();
        if (client_.isConnected()) {
            client_.disconnect();
        }
    }

private:
    bool send(const char *name, ArNetPacket &packet) {
        return client_.isConnected() && client_.dataExists(name) &&
               client_.requestOnce(name, &packet);
    }

    void onSay(const std_msgs::msg::String &msg) {
        ArNetPacket packet;
        packet.strToBuf(msg.data.c_str());
        if (send("say", packet)) {
            RCLCPP_INFO(get_logger(), "Omron saying: %s", msg.data.c_str());
        } else {
            RCLCPP_WARN(get_logger(), "Could not send say. Check the AGV connection.");
        }
    }

    void onVolume(const std_msgs::msg::Int32 &msg) {
        ArNetPacket packet;
        packet.byte4ToBuf(msg.data);
        if (send("setAudioVol", packet)) {
            RCLCPP_INFO(get_logger(), "Setting Omron volume to %d", msg.data);
        } else {
            RCLCPP_WARN(get_logger(), "Could not send setAudioVol. Check the AGV connection.");
        }
    }

    ArClientBase client_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr say_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr volume_sub_;
};

}  // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    Aria::init(Aria::SIGHANDLE_NONE);
    int result = 0;
    try {
        rclcpp::spin(std::make_shared<SpeechNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("speech"), "%s", error.what());
        result = 1;
    }
    Aria::shutdown();
    rclcpp::shutdown();
    return result;
}
