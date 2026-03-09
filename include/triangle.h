#ifndef TRIANGLE_H_
#define TRIANGLE_H_

#include <Eigen/Dense>

struct Triangle{
    Eigen::Vector4f v[3];
    Eigen::Vector4f normal[3];
    Eigen::Vector3f color;
    Eigen::Vector4f light[3];
    Eigen::Vector4f view[3];
};

#endif