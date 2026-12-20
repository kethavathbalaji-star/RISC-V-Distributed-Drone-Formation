#include <iostream>
#include <iomanip>
#include <string>
#include <cmath>
#include <mutex>
#include <chrono>
#include <thread>
#include <atomic>
#include <csignal>

#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/boolean.pb.h>

using namespace std;

// Three-dimensional vector
struct Vector3
{
    double x = 0;
    double y = 0;
    double z = 0;
};

// Stores drone feedback
struct DroneState
{
    Vector3 position;
    bool received = false;
    chrono::steady_clock::time_point lastUpdate;
};

// Controller parameters
constexpr double Kp = 0.5;
constexpr double dt = 0.1;

// Formation offsets
const Vector3 offset1 = {-2, -2, 0};
const Vector3 offset2 = {-2,  2, 0};

// Drone states
DroneState leader;
DroneState follower1;
DroneState follower2;

// Thread synchronization
mutex poseMutex;

// Program shutdown flag
volatile sig_atomic_t running = 1;

void stopController(int)
{
    running = 0;
}

// Receive live drone positions
void poseCallback(const gz::msgs::Pose_V &message)
{
    lock_guard<mutex> lock(poseMutex);

    for (const auto &pose : message.pose())
    {
        DroneState *drone = nullptr;

        if (pose.name() == "leader")
            drone = &leader;

        else if (pose.name() == "follower1")
            drone = &follower1;

        else if (pose.name() == "follower2")
            drone = &follower2;

        if (drone != nullptr)
        {
            drone->position = {
                pose.position().x(),
                pose.position().y(),
                pose.position().z()
            };

            drone->received = true;
            drone->lastUpdate =
                chrono::steady_clock::now();
        }
    }
}

// Calculate desired position
Vector3 desiredPosition(Vector3 leaderPosition,
                        Vector3 offset)
{
    return {
        leaderPosition.x + offset.x,
        leaderPosition.y + offset.y,
        leaderPosition.z + offset.z
    };
}

// Calculate formation error
Vector3 calculateError(Vector3 desired,
                       Vector3 actual)
{
    return {
        desired.x - actual.x,
        desired.y - actual.y,
        desired.z - actual.z
    };
}

// Proportional control and Euler integration
Vector3 nextPosition(Vector3 actual, Vector3 error)
{
    return {
        actual.x + Kp * error.x * dt,
        actual.y + Kp * error.y * dt,
        actual.z + Kp * error.z * dt
    };
}

// Calculate total error
double errorMagnitude(Vector3 error)
{
    return sqrt(
        error.x * error.x +
        error.y * error.y +
        error.z * error.z
    );
}

// Send movement request to Gazebo
bool moveDrone(gz::transport::Node &node,
               const string &name,
               Vector3 position)
{
    gz::msgs::Pose request;
    gz::msgs::Boolean response;

    request.set_name(name);

    request.mutable_position()->set_x(position.x);
    request.mutable_position()->set_y(position.y);
    request.mutable_position()->set_z(position.z);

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

// Check whether feedback is recent
bool validFeedback(const DroneState &drone)
{
    return drone.received &&
        chrono::steady_clock::now() - drone.lastUpdate
        < chrono::seconds(1);
}

int main()
{
    signal(SIGINT, stopController);

    gz::transport::Node node;

    if (!node.Subscribe(
        "/world/empty/pose/info", poseCallback))
    {
        cerr << "Subscription failed." << endl;
        return 1;
    }

    cout << "Formation controller started." << endl;
    cout << "Waiting for drone feedback..." << endl;

    cout << fixed << setprecision(4);

    int step = 0;

    while (running)
    {
        auto cycleStart = chrono::steady_clock::now();

        DroneState L, F1, F2;

        // Safely copy the latest positions
        {
            lock_guard<mutex> lock(poseMutex);

            L = leader;
            F1 = follower1;
            F2 = follower2;
        }

        // Do not move drones without valid feedback
        if (!validFeedback(L) ||
            !validFeedback(F1) ||
            !validFeedback(F2))
        {
            this_thread::sleep_for(
                chrono::milliseconds(100));

            continue;
        }

        // Calculate desired positions
        Vector3 desired1 =
            desiredPosition(L.position, offset1);

        Vector3 desired2 =
            desiredPosition(L.position, offset2);

        // Calculate formation errors
        Vector3 error1 =
            calculateError(desired1, F1.position);

        Vector3 error2 =
            calculateError(desired2, F2.position);

        // Calculate next positions
        Vector3 next1 =
            nextPosition(F1.position, error1);

        Vector3 next2 =
            nextPosition(F2.position, error2);

        // Move both followers
        bool success1 =
            moveDrone(node, "follower1", next1);

        bool success2 =
            moveDrone(node, "follower2", next2);

        if (!success1 || !success2)
        {
            cerr << "Movement request failed."
                 << endl;

            break;
        }

        step++;

        cout << "Step: " << step
             << " | F1 Error: "
             << errorMagnitude(error1)
             << " m | F2 Error: "
             << errorMagnitude(error2)
             << " m" << endl;

        // Target control period: 100 ms
        this_thread::sleep_until(
            cycleStart + chrono::milliseconds(100)
        );
    }

    cout << "Formation controller stopped." << endl;

    return 0;
}