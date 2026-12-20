#include <iostream>
#include <iomanip>
#include <string>
#include <cmath>
#include <mutex>
#include <chrono>
#include <thread>
#include <atomic>
#include <csignal>
#include <deque>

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


struct PositionSample
{
    Vector3 position;
    chrono::steady_clock::time_point time;
};

// Controller parameters
constexpr double Kp = 0.5;
constexpr double dt = 0.1;

constexpr double velocityWindow = 0.5;
constexpr double maxLeaderSpeed = 1.0;

deque<PositionSample> leaderHistory;

// Formation offsets
string followerName;
Vector3 formationOffset;

// Drone states
DroneState leader;
DroneState self;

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
        {
            drone = &leader;
        }
        else if (pose.name() == followerName)
        {
            drone = &self;
        }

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
Vector3 nextPosition(
    Vector3 actual,
    Vector3 error,
    Vector3 leaderVelocity)
{
    return {
        actual.x +
            (leaderVelocity.x + Kp * error.x) * dt,

        actual.y +
            (leaderVelocity.y + Kp * error.y) * dt,

        actual.z +
            (leaderVelocity.z + Kp * error.z) * dt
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


Vector3 estimateLeaderVelocity(
    const DroneState &leaderState)
{
    auto now = leaderState.lastUpdate;

    // Ignore repeated use of the same feedback sample
    if (!leaderHistory.empty() &&
        now <= leaderHistory.back().time)
    {
        return {0.0, 0.0, 0.0};
    }

    leaderHistory.push_back({
        leaderState.position,
        now
    });

    // Retain approximately 0.5 seconds of history
    while (leaderHistory.size() > 2)
    {
        double age = chrono::duration<double>(
            now - leaderHistory[1].time
        ).count();

        if (age >= velocityWindow)
            leaderHistory.pop_front();
        else
            break;
    }

    if (leaderHistory.size() < 2)
        return {0.0, 0.0, 0.0};

    const auto &oldest = leaderHistory.front();
    const auto &latest = leaderHistory.back();

    double elapsed = chrono::duration<double>(
        latest.time - oldest.time
    ).count();

    // Wait until sufficient history is available
    if (elapsed < velocityWindow)
        return {0.0, 0.0, 0.0};

    Vector3 velocity = {
        (latest.position.x - oldest.position.x) / elapsed,
        (latest.position.y - oldest.position.y) / elapsed,
        (latest.position.z - oldest.position.z) / elapsed
    };

    // Reject unrealistic velocity estimates
    if (errorMagnitude(velocity) > maxLeaderSpeed)
    {
        leaderHistory.clear();

        return {0.0, 0.0, 0.0};
    }

    return velocity;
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


// Configure the assigned follower
bool configureFollower(const string &name)
{
    if (name == "follower1")
    {
        followerName = name;

        formationOffset = {
            -2.0, -2.0, 0.0
        };

        return true;
    }

    if (name == "follower2")
    {
        followerName = name;

        formationOffset = {
            -2.0, 2.0, 0.0
        };

        return true;
    }

    return false;
}


int main(int argc, char *argv[])
{
    // Validate command-line arguments
    if (argc != 2)
    {
        cerr << "Usage: distributed_follower "
             << "<follower1|follower2>"
             << endl;

        return 1;
    }

    // Configure the assigned follower
    if (!configureFollower(argv[1]))
    {
        cerr << "Invalid follower name: "
             << argv[1] << endl;

        return 1;
    }

    // Register shutdown handler
    signal(SIGINT, stopController);

    // Create Gazebo Transport node
    gz::transport::Node node;

    // Subscribe to position feedback
    if (!node.Subscribe(
            "/world/empty/pose/info",
            poseCallback))
    {
        cerr << "Subscription failed."
             << endl;

        return 1;
    }

    cout << "Distributed controller started."
         << endl;

    cout << "Controlling: "
         << followerName << endl;

    cout << "Formation offset: ("
         << formationOffset.x << ", "
         << formationOffset.y << ", "
         << formationOffset.z << ")"
         << endl;

    cout << "Waiting for position feedback..."
         << endl;

    cout << fixed << setprecision(4);

    int step = 0;

    while (running)
    {
        auto cycleStart =
            chrono::steady_clock::now();

        // Local copies of drone states
        DroneState L;
        DroneState F;

        {
            lock_guard<mutex> lock(poseMutex);

            L = leader;
            F = self;
        }

        // Validate required feedback
        if (!validFeedback(L) ||
            !validFeedback(F))
        {
            leaderHistory.clear();

            this_thread::sleep_for(
                chrono::milliseconds(100)
            );

            continue;
        }

        // Estimate leader velocity
        Vector3 leaderVelocity =
            estimateLeaderVelocity(L);

        // Calculate desired position
        Vector3 desired =
            desiredPosition(
                L.position,
                formationOffset
            );

        // Calculate formation error
        Vector3 error =
            calculateError(
                desired,
                F.position
            );

        // Calculate next position
        Vector3 next =
            nextPosition(
                F.position,
                error,
                leaderVelocity
            );

        // Move only the assigned follower
        bool success =
            moveDrone(
                node,
                followerName,
                next
            );

        // Handle movement failure
        if (!success)
        {
            cerr << "Movement request failed."
                 << endl;

            return 1;
        }

        step++;

        // Display controller information
        cout << "Step: " << step
             << " | Drone: " << followerName
             << " | Error: "
             << errorMagnitude(error)
             << " m | Leader Vx: "
             << leaderVelocity.x
             << " m/s | Vy: "
             << leaderVelocity.y
             << " m/s | Vz: "
             << leaderVelocity.z
             << " m/s" << endl;

        // Maintain nominal control interval
        this_thread::sleep_until(
            cycleStart +
            chrono::milliseconds(100)
        );
    }

    cout << "Controller stopped: "
         << followerName << endl;

    return 0;
}