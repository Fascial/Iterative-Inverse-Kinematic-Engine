#include <math.h>
#include <stdio.h>

#define pi 3.1415926535

double* calculate_pos(double* angles, double* links, double* pos, int num)
{
    pos[0] = 0;
    pos[1] = 0;
    for (int i = 0; i < num; i++)
    {
        double angle = angles[i];
        double link_len = links[i];
        pos[0] += link_len * cos(angle);
        pos[1] += link_len * sin(angle);
    }
    return pos;
}

double get_x(double* angles, double* links, int len)
{
    double x = 0;
    for (int i = 0; i < len; i++)
        x += links[i] * cos(angles[i]);
    return x;
}

double get_y(double* angles, double* links, int len)
{
    double y = 0;
    for (int i = 0; i < len; i++)
        y += links[i] * sin(angles[i]);
    return y;
}

double* find_angles(double* angles, double* links, double* pos, int iterations, double lr, int len)
{   
    for (int i = 0; i < len; i++)
        angles[i] = pi / 4;
    for (int i = 0; i < iterations; i++)
    {
        double guessx = 0;
        double guessy = 0;
        for (int k = 0; k < len; k++)
        {
            guessx += links[k] * cos(angles[k]);
            guessy += links[k] * sin(angles[k]);
        }

        for (int j = 0; j < len; j++)
        {
            double angle = angles[j];
            double link = links[j];

            double y_portion = (guessy - pos[1]) * cos(angle);
            double x_portion = (guessx - pos[0]) * sin(angle);

            double neg_slope = 2 * link * (x_portion - y_portion);
            double new_angle = angle + lr * neg_slope;
            
            guessx += link * (cos(new_angle) - cos(angle));
            guessy += link * (sin(new_angle) - sin(angle));
            
            angles[j] = new_angle;
        }
    }
    return angles;
}

int main()
{
    // double angles[3] = {-0.871, -0.164997, 1.19230453};
    double links[3] = {0.5, 0.5, 0.5};
    double angles[3] = {pi / 4, pi / 4, pi / 4};
    // double angles[3] = {0.3295669, -1.28496, 0.68903599};
    double pos[2] = {1, 0};
    int iterations = 1000;
    double lr = 0.5;
    // calculate_pos(angles, links, 3);
    find_angles(angles, links, pos, iterations, lr, 3);

    printf("%lf\n", get_x(angles, links, 3));
    printf("%lf\n", get_y(angles, links, 3));

    for (int i = 0; i < 3; i++)
    {
        printf("%lf\n", angles[i]);
    }
    return 0;
}