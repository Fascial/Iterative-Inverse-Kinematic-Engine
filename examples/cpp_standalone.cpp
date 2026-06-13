#include <iostream>
#include <iomanip>
#include <math.h>
#include <vector>
#include <string>
#include <chrono>

using namespace std;

const double pi = 3.1415926535;

double degrees(double radians)
{
    return radians * 180 / pi;
}

class Position
{
public:
    double x;
    double y;
    Position(double _x, double _y) : x(_x), y(_y) {}

    void print_pos()
    {
        cout << fixed << setprecision(4) << "(" << x << ", " << y << ")";
    }
};

class RoboticArm
{
public:
    vector<double> link_lens;
    int num_links;

    RoboticArm(vector<double> _link_lens) : link_lens(_link_lens), num_links(_link_lens.size()) {}

    Position calculate_pos(vector<double> angles)
    {
        Position pos(0, 0);
        for (int i = 0; i < num_links; i++)
        {
            pos.x += link_lens[i] * cos(angles[i]);
            pos.y += link_lens[i] * sin(angles[i]);
        }
        return pos;
    }

    double calculate_loss(vector<double> guess, Position required_pos)
    {
        Position guess_pos = calculate_pos(guess);
        return pow(required_pos.x - guess_pos.x, 2) + pow(required_pos.y - guess_pos.y, 2);
    }

    vector<double> find_angles(Position pos, int iterations = 1000, double lr = 0.5, vector<double> prev_angles = {})
    {
        vector<double> angles;

        if (prev_angles.size() == num_links)
            angles = prev_angles;
        else
            for (int i = 0; i < num_links; i++)
                angles.push_back(pi / 4.0); // Start at 45 degrees

        for (int i = 0; i < iterations; i++)
        {
            Position guess_pos = calculate_pos(angles);
            for (int j = 0; j < num_links; j++)
            {
                double angle = angles[j];
                double link = link_lens[j];

                double y_portion = (guess_pos.y - pos.y) * cos(angle);
                double x_portion = (guess_pos.x - pos.x) * sin(angle);
                double slope = 2 * link * (y_portion - x_portion);
                double new_angle = angle - lr * slope;

                guess_pos.x += link * (cos(new_angle) - cos(angle));
                guess_pos.y += link * (sin(new_angle) - sin(angle));

                angles[j] = new_angle;
            }
        }
        return angles;
    }

    void print_angles(vector<double> angles)
    {
        cout << "[ ";
        for (double angle : angles)
            cout << fixed << setprecision(2) << degrees(angle) << " ";
        cout << "]";
    }
};

void print_help()
{
    cout << "Usage: cpp_standalone [OPTIONS]\n"
         << "Options:\n"
         << "  --links <N>        Number of links (default: 3)\n"
         << "  --target-x <X>     Target X coordinate (default: 1.0)\n"
         << "  --target-y <Y>     Target Y coordinate (default: 1.0)\n"
         << "  --benchmark        Enable benchmark mode\n"
         << "  --help             Show this message\n";
}

int main(int argc, char *argv[])
{
    int num_links = 3;
    double target_x = 1.0;
    double target_y = 1.0;
    bool benchmark = false;

    // Parse CLI arguments
    for (int i = 1; i < argc; i++)
    {
        string arg = argv[i];
        if (arg == "--links" && i + 1 < argc)
        {
            num_links = stoi(argv[++i]);
        }
        else if (arg == "--target-x" && i + 1 < argc)
        {
            target_x = stod(argv[++i]);
        }
        else if (arg == "--target-y" && i + 1 < argc)
        {
            target_y = stod(argv[++i]);
        }
        else if (arg == "--benchmark")
        {
            benchmark = true;
        }
        else if (arg == "--help")
        {
            print_help();
            return 0;
        }
        else
        {
            cout << "Unknown argument: " << arg << "\n";
            print_help();
            return 1;
        }
    }

    vector<double> link_lens(num_links, 0.5); // Each link is 0.5 length
    RoboticArm arm(link_lens);
    Position desired_pos(target_x, target_y);

    cout << " IIK Engine C++\n";
    cout << "Configuration: " << num_links << " Links (0.5 length each)\n";
    cout << "Target Pos   : ";
    desired_pos.print_pos();

    if (benchmark)
    {
        auto start = chrono::high_resolution_clock::now();
        int runs = 1000;
        for (int i = 0; i < runs; i++)
        {
            arm.find_angles(desired_pos, 1000, 0.5);
        }
        auto end = chrono::high_resolution_clock::now();
        chrono::duration<double, std::milli> ms = end - start;
        cout << "Benchmark    : " << ms.count() / runs << " ms per IK solve\n";
    }

    vector<double> angles = arm.find_angles(desired_pos);
    Position achieved_pos = arm.calculate_pos(angles);

    cout << "Joint Angles : ";
    arm.print_angles(angles);
    cout << "\nAchieved Pos : ";
    achieved_pos.print_pos();
    cout << "\nSpatial Error: " << fixed << setprecision(6) << sqrt(arm.calculate_loss(angles, desired_pos)) << "\n";
    return 0;
}
