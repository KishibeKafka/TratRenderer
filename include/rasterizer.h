#ifndef RASTERIZER_H
#define RASTERIZER_H

#include <Eigen/Dense>
#include <vector>
#include "triangle.h"

class Rasterizer {
private:
    int width;
    int height;
    std::vector<Eigen::Vector3f> frame_buffer;
    std::vector<float> z_buffer;
public:
    struct Camera{
        Eigen::Vector4f positon;
        Eigen::Vector4f dir;
        Eigen::Vector4f up;
        float fov;
        float aspect;
    } camera;
    std::vector<Triangle> triangles;
    Eigen::Vector4f light_pos;
    Eigen::Vector3f light_indensity;

    Rasterizer(int width, int height);

    void clear();

    Eigen::Vector3f get_color_at(int x, int y);

    void transform();
    void rasterize();

    bool inside_triangle(float x, float y, const Triangle& t);

    void get_model_matrix(Eigen::Matrix4f& model);
    void get_view_matrix(Eigen::Matrix4f& view);
    void get_projection_matrix(Eigen::Matrix4f& projection, float n, float f);
    void get_AABB(Triangle& triangle, float& min_x, float& max_x, float& min_y, float& max_y);
    void calculate_barycentric(float x, float y, const Triangle& t, float& alpha, float& beta, float& gamma);

    Eigen::Vector3f shade(Triangle& triangle, float x, float y, float alpha, float beta, float gamma);
};


#endif