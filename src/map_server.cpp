// ROS OMRON driver
//------------------

#include <ArNetworking/ArClientRatioDrive.h>
#include <ArNetworking/ArNetworking.h>
#include <Aria/Aria.h>
#include <angles/angles.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>
#include <nav_msgs/msg/map_meta_data.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/srv/get_map.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

ArMap arMap;
ArClientBase client;
ArTime start;

nav_msgs::msg::MapMetaData meta_data_message_;
nav_msgs::srv::GetMap::Response map_resp_;

int mapped = 0;

void handleGetMapName(ArNetPacket *packet) {
    char buffer[512];

    packet->bufToStr(buffer, sizeof(buffer));
    printf("MapFile: %s\n", buffer);
}

void handleGetMap(ArNetPacket *packet) {
    char buffer[10000];

    if (packet->getDataReadLength() == packet->getDataLength()) {
        printf("Empty packet signifying end of map (for central forward)\n ");
        return;
    }

    packet->bufToStr(buffer, sizeof(buffer));
    // if we got an end of line char instead of a line it means the map
    // is over
    if (buffer[0] == '\0') {
        printf("First line \n %.*s", 20, buffer);

        printf("Map took %g seconds\n", start.mSecSince() / 1000.0);
        arMap.parsingComplete();

        int n_points = arMap.getNumPoints();
        printf("Map has %d points\n", n_points);

        std::vector<ArPose> *point_list = new std::vector<ArPose>(n_points);
        point_list = arMap.getPoints();

        int res = arMap.getResolution();
        printf("Map has resolution of %dmm\n", res);

        ArPose minPose, maxPose;
        minPose = arMap.getMinPose();
        maxPose = arMap.getMaxPose();

        printf("Map has Min Coords of (%f %f) mm\n", minPose.getX(),
               minPose.getY());
        printf("Map has Min Coords of (%f %f) mm\n", maxPose.getX(),
               maxPose.getY());

        int gridX = (maxPose.getX() - minPose.getX()) / res;
        int gridY = (maxPose.getY() - minPose.getY()) / res;

        printf("Map has grid of (%d %d) mm\n", gridX, gridY);

        map_resp_.map.info.width = gridX;
        map_resp_.map.info.height = gridY;
        map_resp_.map.info.resolution = res / 1000.0;

        map_resp_.map.info.origin.position.x = minPose.getX() / 1000.0;
        // Y? map_resp_.map.info.origin.position.y = minPose.getY() /
        1000.0;  // X?

        map_resp_.map.info.map_load_time = rclcpp::Clock(RCL_ROS_TIME).now();
        map_resp_.map.header.frame_id = "map";
        map_resp_.map.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
        // ROS_INFO("Read a %d X %d map @ %.3lf m/cell",
        // map_resp_.map.info.width,
        //          map_resp_.map.info.height, map_resp_.map.info.resolution);
        meta_data_message_ = map_resp_.map.info;

        // Lets fill some datas
        map_resp_.map.data.resize(gridX * gridY);

        // Iterate through points and fill
        for (int i = 0; i < point_list->size(); i++) {
            int coord =
                gridX * ((point_list->at(i).getY() - minPose.getY()) / res) +
                (point_list->at(i).getX() - minPose.getX()) /
                    res;  // Y is flipped apparent
            // printf("Point at Coord %d of %d\n", coord, gridX*gridY);
            map_resp_.map.data[coord] = 100;
        }

        mapped = 1;
    }

    else {
        // The header has changed but it still works with the old format for
        // what we want.
        char *header_location = strstr(buffer, "2D-Map-Ex4");
        if (header_location != NULL) /* Old header found */
        {
            buffer[6] = '\0';  // Cut the -EX4 off
        }

        // printf("line '%s'\n", buffer);
        arMap.parseLine(buffer);
    }
}

int main(int argc, char **argv) {
    ArGlobalFunctor1<ArNetPacket *> getMapNameCB(handleGetMapName);
    ArGlobalFunctor1<ArNetPacket *> getMapCB(handleGetMap);

    // Init ROS
    rclcpp::init(argc, argv);
    // ros::init(argc, argv, "omron");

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

    client.addHandler("getMap", &getMapCB);
    client.addHandler("getMapName", &getMapNameCB);
    client.requestOnce("getMapName");
    start.setToNow();
    client.requestOnce("getMap");

    client.runAsync();

    while (!mapped) {
        sleep(1);
    }

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

    auto map_pub =
        node->create_publisher<nav_msgs::msg::OccupancyGrid>("map", qos);

    auto metadata_pub =
        node->create_publisher<nav_msgs::msg::MapMetaData>("map_metadata", 1);

    metadata_pub->publish(meta_data_message_);
    map_pub->publish(map_resp_.map);

    // ros::Publisher map_pub;
    // ros::Publisher metadata_pub;

    // // Latched publisher for metadata
    // metadata_pub = n.advertise<nav_msgs::MapMetaData>("map_metadata", 1,
    // true); metadata_pub.publish(meta_data_message_);

    // // Latched publisher for data
    // map_pub = n.advertise<nav_msgs::OccupancyGrid>("map", 1, true);
    // map_pub.publish(map_resp_.map);

    rclcpp::spin(node);

    client.disconnect();
    Aria::exit(0);
}