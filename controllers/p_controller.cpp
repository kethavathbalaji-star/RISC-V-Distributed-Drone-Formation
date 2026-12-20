#include <iostream>
#include <iomanip>
using namespace std;

int main()
{
    // Controller parameters
    double Kp = 0.5;
    double dt = 0.1;

    // Initial positions
    double leader_x = 3.0;
    double follower_x = -2.0;

    // Formation offset
    double offset_x = -2.0;

    // Desired follower position
    double desired_x = leader_x + offset_x;

    cout << fixed << setprecision(4);

    for (int i = 0; i < 100; i++)
    {
        // Calculate position error
        double error = desired_x - follower_x;

        // Calculate commanded velocity
        double velocity = Kp * error;

        // Update follower position
        follower_x = follower_x + velocity * dt;

        // Display results
        cout << "Step: " << i + 1
             << " | Position: " << follower_x
             << " | Error: " << error
             << " | Velocity: " << velocity
             << endl;
    }

    return 0;
}