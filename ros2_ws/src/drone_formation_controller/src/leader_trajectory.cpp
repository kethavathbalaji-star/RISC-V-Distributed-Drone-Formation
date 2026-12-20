#include <iostream>
#include <chrono>
#include <thread>
#include <csignal>

#include <gz/transport/Node.hh>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/boolean.pb.h>

using namespace std;

// Trajectory parameters
constexpr double velocity = 0.5;
constexpr double dt = 0.1;
constexpr int totalSteps = 200;

volatile sig_atomic_t running = 1;

void stopController(int)
{
    running = 0;
}

// Update leader position in Gazebo
bool moveLeader(gz::transport::Node &node,
                double x, double y, double z)
{
    gz::msgs::Pose request;
    gz::msgs::Boolean response;

    request.set_name("leader");

    request.mutable_position()->set_x(x);
    request.mutable_position()->set_y(y);
    request.mutable_position()->set_z(z);

    request.mutable_orientation()->set_w(1.0);

    bool result = false;

    bool executed = node.Request(
        "/world/empty/set_pose",
        request,
        1000,
        response,
        result
    );

    return executed && result && response.data();
}

int main()
{
    signal(SIGINT, stopController);

    gz::transport::Node node;

    double x = 0.0;
    double y = 0.0;
    double z = 2.0;

    // Set initial leader position
    if (!moveLeader(node, x, y, z))
    {
        cerr << "Failed to initialize leader." << endl;
        return 1;
    }

    cout << "Leader trajectory initialized." << endl;
    cout << "Waiting for formation to settle..." << endl;

    // Allow followers to reach initial formation
    for (int i = 0; i < 200 && running; i++)
    {
        this_thread::sleep_for(
            chrono::milliseconds(100));
    }

    if (!running)
        return 0;

    cout << "Starting straight-line trajectory."
         << endl;

    for (int step = 1;
         step <= totalSteps && running;
         step++)
    {
        auto cycleStart =
            chrono::steady_clock::now();

        // Calculate next leader position
        x += velocity * dt;

        // Send position to Gazebo
        if (!moveLeader(node, x, y, z))
        {
            cerr << "Leader movement failed."
                 << endl;

            return 1;
        }

        cout << "Step: " << step
             << " | X: " << x
             << " | Y: " << y
             << " | Z: " << z
             << endl;

        this_thread::sleep_until(
            cycleStart + chrono::milliseconds(100)
        );
    }

    cout << "Leader trajectory stopped." << endl;

    return 0;
}