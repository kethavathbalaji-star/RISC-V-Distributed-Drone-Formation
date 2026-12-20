#include <iostream>
#include <iomanip>
#include <string>

#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>

// Callback function
void poseCallback(const gz::msgs::Pose_V &message)
{
    for (const auto &pose : message.pose())
    {
        const std::string &name = pose.name();

        // Process only our three drones
        if (name == "leader" ||
            name == "follower1" ||
            name == "follower2")
        {
            const auto &position = pose.position();

            std::cout << std::fixed
                      << std::setprecision(3);

            std::cout << name
                      << " | X: " << position.x()
                      << " | Y: " << position.y()
                      << " | Z: " << position.z()
                      << std::endl;
        }
    }
}

int main()
{
    gz::transport::Node node;

    const std::string topic = "/world/empty/pose/info";

    // Subscribe to Gazebo pose information
    if (!node.Subscribe(topic, poseCallback))
    {
        std::cerr << "Failed to subscribe to: "
                  << topic << std::endl;

        return 1;
    }

    std::cout << "Successfully subscribed to: "
              << topic << std::endl;

    std::cout << "Waiting for drone positions..."
              << std::endl;

    gz::transport::waitForShutdown();

    return 0;
}