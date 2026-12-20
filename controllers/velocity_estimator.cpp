#include <iostream>
#include <iomanip>

using namespace std;

struct Vector3
{
    double x;
    double y;
    double z;
};

Vector3 estimateVelocity(
    const Vector3 &current,
    const Vector3 &previous,
    double dt)
{
    if (dt <= 0.0)
    {
        return {0.0, 0.0, 0.0};
    }

    return {
        (current.x - previous.x) / dt,
        (current.y - previous.y) / dt,
        (current.z - previous.z) / dt
    };
}

int main()
{
    Vector3 previous = {0.0, 0.0, 2.0};

    double dt = 0.1;

    cout << fixed << setprecision(4);

    for (int step = 1; step <= 10; step++)
    {
        Vector3 current = {
            step * 0.05,
            0.0,
            2.0
        };

        Vector3 velocity =
            estimateVelocity(
                current,
                previous,
                dt
            );

        cout << "Step: " << step
             << " | Position X: " << current.x
             << " | Vx: " << velocity.x
             << " | Vy: " << velocity.y
             << " | Vz: " << velocity.z
             << endl;

        previous = current;
    }

    return 0;
}