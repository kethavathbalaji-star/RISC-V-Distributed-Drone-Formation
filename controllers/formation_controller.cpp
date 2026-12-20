#include <iostream>
#include <iomanip>
#include <cmath>
using namespace std;

// Represents a three-dimensional vector
struct Vector3
{
    double x;
    double y;
    double z;
};

// Controller parameters
const double Kp = 0.5;
const double dt = 0.1;

// Calculate desired follower position
Vector3 desiredPosition(Vector3 leader, Vector3 offset)
{
    return {
        leader.x + offset.x,
        leader.y + offset.y,
        leader.z + offset.z
    };
}

// Calculate formation error
Vector3 calculateError(Vector3 desired, Vector3 actual)
{
    return {
        desired.x - actual.x,
        desired.y - actual.y,
        desired.z - actual.z
    };
}

// Proportional control law
Vector3 calculateVelocity(Vector3 error)
{
    return {
        Kp * error.x,
        Kp * error.y,
        Kp * error.z
    };
}

// Update follower position
void updatePosition(Vector3 &position, Vector3 velocity)
{
    position.x += velocity.x * dt;
    position.y += velocity.y * dt;
    position.z += velocity.z * dt;
}

// Calculate total position error
double errorMagnitude(Vector3 error)
{
    return sqrt(
        error.x * error.x +
        error.y * error.y +
        error.z * error.z
    );
}

// Display a vector
void printVector(Vector3 v)
{
    cout << "(" << v.x << ", "
                << v.y << ", "
                << v.z << ")";
}

int main()
{
    Vector3 leader = {3, 0, 2};

    Vector3 follower1 = {-2, -3, 1};
    Vector3 follower2 = {-3, 4, 3};

    Vector3 offset1 = {-2, -2, 0};
    Vector3 offset2 = {-2, 2, 0};

    cout << fixed << setprecision(4);

    for (int i = 0; i < 100; i++)
    {
        // Step 1: Calculate desired positions
        Vector3 desired1 = desiredPosition(leader, offset1);
        Vector3 desired2 = desiredPosition(leader, offset2);

        // Step 2: Calculate position errors
        Vector3 error1 = calculateError(desired1, follower1);
        Vector3 error2 = calculateError(desired2, follower2);

        // Step 3: Calculate control velocities
        Vector3 velocity1 = calculateVelocity(error1);
        Vector3 velocity2 = calculateVelocity(error2);

        // Step 4: Update positions
        updatePosition(follower1, velocity1);
        updatePosition(follower2, velocity2);

        // Step 5: Measure remaining error
        error1 = calculateError(desired1, follower1);
        error2 = calculateError(desired2, follower2);

        cout << "\nStep: " << i + 1 << endl;

        cout << "Follower 1: ";
        printVector(follower1);
        cout << " | Error: " << errorMagnitude(error1) << endl;

        cout << "Follower 2: ";
        printVector(follower2);
        cout << " | Error: " << errorMagnitude(error2) << endl;
    }

    return 0;
}