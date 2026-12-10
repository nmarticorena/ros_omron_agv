// ROS OMRON driver
//------------------

#include <ArNetworking/ArClientRatioDrive.h>
#include <ArNetworking/ArNetworking.h>
#include <Aria/Aria.h>
// #include <ros/ros.h>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

class laserPub {
   public:
    // Constructor sets up the rostop
    laserPub(ArClientBase *client, std::shared_ptr<rclcpp::Node> nh,
             std::string name = "Laser_1Current", std::string topic = "/laser");

    // The laser callback is called when data is sent from the robot and
    // publishes to ROS
    void laser_cb(ArNetPacket *packet);

   protected:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr laser_pub;
    ArClientBase *myClient;
    std::shared_ptr<rclcpp::Node> _nh;

    // Don't understand the ArFunctors but this is how they do it
    ArFunctor1C<laserPub, ArNetPacket *> myLaserCB;
};

// Setup laserpub
laserPub::laserPub(ArClientBase *client, std::shared_ptr<rclcpp::Node> nh,
                   std::string name, std::string topic)
    : myClient(client), _nh(nh), myLaserCB(this, &laserPub::laser_cb) {
    // Make the publisher
    laser_pub = _nh->create_publisher<sensor_msgs::msg::PointCloud2>(topic, 10);

    myClient->addHandler(name.c_str(), &myLaserCB);

    myClient->request(name.c_str(),
                      200);  // Assumes rate of 5hz, TODO could be param

    RCLCPP_INFO(nh->get_logger(), "Setup Callback for %s publishing on %s",
                name.c_str(), topic.c_str());
}

void laserPub::laser_cb(ArNetPacket *packet) {
    // sensor_msgs::msg::PointCloud2 myScan;

    auto myScan = sensor_msgs::msg::PointCloud2();

    // ros::Time::now();
    myScan.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    myScan.header.frame_id = "map";

    int x, y;
    int numReadings;
    int i;

    numReadings = packet->bufToByte4();

    // Setup the PointCloud2 MSG
    myScan.height = 1;
    myScan.width = numReadings;
    myScan.fields.resize(3);
    myScan.fields[0].name = "x";
    myScan.fields[0].offset = 0;
    myScan.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    myScan.fields[0].count = 1;
    myScan.fields[1].name = "y";
    myScan.fields[1].offset = 4;
    myScan.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    myScan.fields[1].count = 1;
    myScan.fields[2].name = "z";
    myScan.fields[2].offset = 8;
    myScan.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    myScan.fields[2].count = 1;
    myScan.point_step = 12;
    myScan.row_step = myScan.point_step * myScan.width;
    myScan.data.resize(myScan.row_step * myScan.height);
    myScan.is_dense = false;

    if (numReadings == 0) {
        RCLCPP_INFO(_nh->get_logger(), "No readings for sensor %s\n\n",
                    myClient->getName(packet));
        return;
    }

    for (i = 0; i < numReadings; i++) {
        x = packet->bufToByte4();
        y = packet->bufToByte4();

        float *pstep = (float *)&myScan.data[i * myScan.point_step];

        // Copy XYZ
        pstep[0] = x / 1000.0;
        pstep[1] = y / 1000.0;
        pstep[2] = 0;
    }

    laser_pub->publish(myScan);
}

int main(int argc, char **argv) {
    // Init ROS
    // ros::init(argc, argv, "omron");
    rclcpp::init(argc, argv);

    // make node handle
    // ros::NodeHandle n, np("~");
    auto node = rclcpp::Node::make_shared("omron");

    // Aria
    Aria::init();

    // Create our client object.
    ArClientBase client;

    // Set the magical protocol
    client.enforceProtocolVersion("5MTX");

    // Settings
    ArArgumentBuilder args;

    // HOST
    args.addPlain("-host");
    node->declare_parameter("host", "10.10.10.10");
    std::string host = node->get_parameter("host").as_string();
    RCLCPP_INFO(node->get_logger(), "Host: %s", host.c_str());
    args.addPlain(host.c_str());

    // PORT
    args.addPlain("-p");
    node->declare_parameter("port", "7272");
    std::string port = node->get_parameter("port").as_string();
    RCLCPP_INFO(node->get_logger(), "Port: %s", port.c_str());
    args.addPlain(port.c_str());

    // USER
    args.addPlain("-u");
    node->declare_parameter("user", "steve");
    std::string user = node->get_parameter("user").as_string();
    RCLCPP_INFO(node->get_logger(), "User: %s", user.c_str());
    args.addPlain(user.c_str());

    // NO PASSWD
    args.addPlain("-np");

    ArClientSimpleConnector clientConnector(&args);

    // Reard in args
    clientConnector.parseArgs();

    // Connect
    if (!clientConnector.connectClient(&client)) {
        if (client.wasRejected()) {
            RCLCPP_ERROR(node->get_logger(),
                         "Server '%s' rejected connection, exiting\n",
                         client.getHost());
        } else {
            RCLCPP_ERROR(node->get_logger(),
                         "Could not connect to server '%s', exiting\n",
                         client.getHost());
        }
        exit(1);
    }

    RCLCPP_INFO(node->get_logger(), "Connected to server.\n");

    // Setup the laser pub object
    laserPub pub(&client, node);

    // Setup the laser_low pub object
    laserPub pub_low(&client, node, "Laser_2Current", "/laser_low");

    client.runAsync();

    // ros::spin();
    rclcpp::spin(node);

    client.disconnect();
    Aria::exit(0);
}