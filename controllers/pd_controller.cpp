#include <iostream>
#include <iomanip>
#include <cmath>

using namespace std;

constexpr double Kp = 0.5;
constexpr double Kd = 0.1;
constexpr double dt = 0.1;

constexpr double tolerance = 0.01;
constexpr int totalSteps = 150;

int main()
{
    double desiredPosition = 1.0;

    double positionP = -2.0;
    double positionPD = -2.0;

    double previousErrorPD =
        desiredPosition - positionPD;

    int settlingStepP = -1;
    int settlingStepPD = -1;

    cout << fixed << setprecision(4);

    cout << "P vs PD Controller Comparison\n\n";

    for (int step = 1; step <= totalSteps; step++)
    {
        // Proportional controller
        double errorP =
            desiredPosition - positionP;

        double velocityP = Kp * errorP;

        // Proportional-Derivative controller
        double errorPD =
            desiredPosition - positionPD;

        double derivative =
            (errorPD - previousErrorPD) / dt;

        double velocityPD =
            Kp * errorPD + Kd * derivative;

        // Update follower positions
        positionP += velocityP * dt;

        positionPD += velocityPD * dt;

        // Store error for the next iteration
        previousErrorPD = errorPD;

        // Calculate errors after movement
        double remainingErrorP =
            desiredPosition - positionP;

        double remainingErrorPD =
            desiredPosition - positionPD;

        // Detect entry into the error tolerance
        if (settlingStepP == -1 &&
            abs(remainingErrorP) <= tolerance)
        {
            settlingStepP = step;
        }

        if (settlingStepPD == -1 &&
            abs(remainingErrorPD) <= tolerance)
        {
            settlingStepPD = step;
        }

        cout << "Step: " << step
             << " | P Error: "
             << remainingErrorP
             << " | PD Error: "
             << remainingErrorPD
             << " | Derivative: "
             << derivative
             << endl;
    }

    cout << "\nFinal Results\n";

    cout << "P Final Position: "
         << positionP << endl;

    cout << "PD Final Position: "
         << positionPD << endl;

    cout << "P Final Error: "
         << abs(desiredPosition - positionP)
         << " m" << endl;

    cout << "PD Final Error: "
         << abs(desiredPosition - positionPD)
         << " m" << endl;

    if (settlingStepP != -1)
    {
        cout << "P First Tolerance Entry: "
             << settlingStepP * dt
             << " seconds" << endl;
    }
    else
    {
        cout << "P did not reach tolerance\n";
    }

    if (settlingStepPD != -1)
    {
        cout << "PD First Tolerance Entry: "
             << settlingStepPD * dt
             << " seconds" << endl;
    }
    else
    {
        cout << "PD did not reach tolerance\n";
    }

    return 0;
}