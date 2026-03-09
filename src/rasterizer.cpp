#include "rasterizer.h"

#include <cmath>
#include <iostream>

Rasterizer::Rasterizer(int width, int height) : width(width), height(height) {
    frame_buffer.resize(width * height, Eigen::Vector3f(0.0f, 0.0f, 0.0f));
    z_buffer.resize(width * height, -std::numeric_limits<float>::infinity());
    camera.positon = Eigen::Vector4f(1.0f, .0f, .0f, 1.0f);
    camera.dir = Eigen::Vector4f(-1.0f, .0f, .0f, 0.0f);
    camera.up = Eigen::Vector4f(.0f, 1.0f, .0f, 0.0f);
    camera.fov = 90.0f;
    camera.aspect = static_cast<float>(width) / height;

    light_pos = Eigen::Vector4f(0.0f, 1.0f, -1.0f, 1.0f);
    light_indensity = Eigen::Vector3f(1.0f, 1.0f, 1.0f);
}

void Rasterizer::clear() {
    std::fill(frame_buffer.begin(), frame_buffer.end(), Eigen::Vector3f(0.0f, 0.0f, 0.0f));
}

Eigen::Vector3f Rasterizer::get_color_at(int x, int y){
    if (x < 0 || x >= width || y < 0 || y >= height) {
        return Eigen::Vector3f(0.0f, 0.0f, 0.0f); // Out of bounds, return black
    }
    return frame_buffer[y * width + x];
}

void Rasterizer::get_AABB(Triangle& triangle, float& min_x, float& max_x, float& min_y, float& max_y) {
    min_x = std::min({triangle.v[0].x(), triangle.v[1].x(), triangle.v[2].x()});
    max_x = std::max({triangle.v[0].x(), triangle.v[1].x(), triangle.v[2].x()});
    min_y = std::min({triangle.v[0].y(), triangle.v[1].y(), triangle.v[2].y()});
    max_y = std::max({triangle.v[0].y(), triangle.v[1].y(), triangle.v[2].y()});
}

void Rasterizer::transform() {
    Eigen::Matrix4f model, view, projection;
    get_model_matrix(model);
    get_view_matrix(view);
    get_projection_matrix(projection, 0.1f, 100.0f);
    Eigen::Matrix4f mv = view * model;
    Eigen::Matrix4f normal_matrix = mv.inverse().transpose();

    // 先变换到相机坐标
    light_pos = view * light_pos;
    for (auto& triangle : triangles) {
        for (int i = 0; i < 3; ++i) {
            triangle.v[i] = mv * triangle.v[i];
            triangle.normal[i] = normal_matrix * triangle.normal[i];
            triangle.normal[i].w() = 0.0f; // Ensure w is 0 for direction vector
            triangle.normal[i].normalize(); 
            Eigen::Vector4f lp;
            lp << light_pos.x(), light_pos.y(), light_pos.z(), triangle.v[i].w();
            triangle.light[i] = lp - triangle.v[i];
            triangle.light[i].w() = 0.0f;
            triangle.light[i].normalize();
            Eigen::Vector4f cp;
            cp << 0.0f, 0.0f, 0.0f, triangle.v[i].w(); // 相机坐标系下相机位置为原点
            triangle.view[i] = cp - triangle.v[i];
            triangle.view[i].w() = 0.0f;
            triangle.view[i].normalize();
        }
    }

    for (auto& triangle : triangles) {
        // mvp transformation
        for (int i = 0; i < 3; ++i) {
            // P Transform vertex
            triangle.v[i] = projection * triangle.v[i];

            // Perspective divide
            triangle.v[i].x() /= triangle.v[i].w();
            triangle.v[i].y() /= triangle.v[i].w();
            triangle.v[i].z() /= triangle.v[i].w();
            triangle.v[i].w() = 1.0f;
        }
        // Viewport transformation
        Eigen::Matrix4f viewport;
        viewport << width / 2.0f, 0, 0, width / 2.0f,
                    0, height / 2.0f, 0, height / 2.0f,
                    0, 0, 1, 0,
                    0, 0, 0, 1;
        for (int i = 0; i < 3; ++i) {
            triangle.v[i] = viewport * triangle.v[i];
        }
    }
}

void Rasterizer::rasterize() {
    // Implementation for rasterization logic
    for (auto& triangle : triangles) {
        // AABB
        float min_x, max_x, min_y, max_y;
        get_AABB(triangle, min_x, max_x, min_y, max_y);
        
        // Clamp AABB to screen bounds
        int min_x_clamped = std::max(0, static_cast<int>(std::floor(min_x)));
        int max_x_clamped = std::min(width - 1, static_cast<int>(std::ceil(max_x)));
        int min_y_clamped = std::max(0, static_cast<int>(std::floor(min_y)));
        int max_y_clamped = std::min(height - 1, static_cast<int>(std::ceil(max_y)));

        // Rasterization
        for (int x = min_x_clamped; x <= max_x_clamped; ++x) {
            for (int y = min_y_clamped; y <= max_y_clamped; ++y) {
                if (inside_triangle(x + 0.5f, y + 0.5f, triangle)) {
                    float alpha, beta, gamma;
                    calculate_barycentric(x + 0.5f, y + 0.5f, triangle, alpha, beta, gamma); // 计算重心坐标
                    float z = alpha * triangle.v[0].z() + beta * triangle.v[1].z() + gamma * triangle.v[2].z(); // 插值计算深度
                    if (z > z_buffer[y * width + x] && z < 0) {
                        z_buffer[y * width + x] = z;
                        frame_buffer[y * width + x] = shade(triangle, x + 0.5f, y + 0.5f, alpha, beta, gamma);
                    }
                }
            }
        }
    }
}

Eigen::Vector3f Rasterizer::shade(Triangle& triangle, float x, float y, float alpha, float beta, float gamma) {
    Eigen::Vector3f v0 = triangle.v[0].head<3>();
    Eigen::Vector3f v1 = triangle.v[1].head<3>();
    Eigen::Vector3f v2 = triangle.v[2].head<3>();

    // 法线
    Eigen::Vector3f normal = alpha * triangle.normal[0].head<3>() + beta * triangle.normal[1].head<3>() + gamma * triangle.normal[2].head<3>();
    normal.normalize();

    // 光照方向
    Eigen::Vector3f light_dir = alpha * triangle.light[0].head<3>() + beta * triangle.light[1].head<3>() + gamma * triangle.light[2].head<3>();
    light_dir.normalize();

    // 视线方向
    Eigen::Vector3f view_dir = alpha * triangle.view[0].head<3>() + beta * triangle.view[1].head<3>() + gamma * triangle.view[2].head<3>();
    view_dir.normalize();

    // Binn-Phong
    float k_a = 0.05f;
    int p = 125;
    float k_d = 0.7f;
    float k_s = 0.2f;
    Eigen::Vector3f I_a(0.8f, 0.8f, 0.8f);
    Eigen::Vector3f h = (light_dir + view_dir).normalized();

    Eigen::Vector3f color(0.0f, 0.0f, 0.0f);

    // Ambient
    Eigen::Vector3f ambient = k_a * I_a;
    // Diffuse
    float diff = std::max(0.0f, normal.dot(light_dir));
    Eigen::Vector3f diffuse = k_d * diff * light_indensity;
    // Specular
    float spec = std::pow(std::max(0.0f, normal.dot(h)), p);
    Eigen::Vector3f specular = k_s * spec * light_indensity;

    color = ambient + diffuse + specular;

    return color;
}

void Rasterizer::calculate_barycentric(float x, float y, const Triangle& t, float& alpha, float& beta, float& gamma){
    Eigen::Vector3f v0 = t.v[0].head<3>();
    Eigen::Vector3f v1 = t.v[1].head<3>();
    Eigen::Vector3f v2 = t.v[2].head<3>();

    alpha = ((y - v1.y()) * (v2.x() - v1.x()) - (x - v1.x()) * (v2.y() - v1.y())) /
            ((v0.y() - v1.y()) * (v2.x() - v1.x()) - (v0.x() - v1.x()) * (v2.y() - v1.y()));
    beta = ((y - v2.y()) * (v0.x() - v2.x()) - (x - v2.x()) * (v0.y() - v2.y())) /
           ((v1.y() - v2.y()) * (v0.x() - v2.x()) - (v1.x() - v2.x()) * (v0.y() - v2.y()));
    gamma = 1.0f - alpha - beta;
}


void Rasterizer::get_model_matrix(Eigen::Matrix4f& model){
    model = Eigen::Matrix4f::Identity();
}

void Rasterizer::get_view_matrix(Eigen::Matrix4f& view){
    view = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f translate;
    translate << 1, 0, 0, -camera.positon.x(),
                 0, 1, 0, -camera.positon.y(),
                 0, 0, 1, -camera.positon.z(),
                 0, 0, 0, 1;
    Eigen::Vector3f gcrosst = camera.dir.head<3>().cross(camera.up.head<3>()).normalized();
    Eigen::Matrix4f rotate;
    rotate << gcrosst.x(), gcrosst.y(), gcrosst.z(), 0,
              camera.up.x(), camera.up.y(), camera.up.z(), 0,
              -camera.dir.x(), -camera.dir.y(), -camera.dir.z(), 0,
              0, 0, 0, 1;
    view = rotate * translate;
}

void Rasterizer::get_projection_matrix(Eigen::Matrix4f& projection, float n, float f){
    projection = Eigen::Matrix4f::Zero();

    float tan_half_fov = tanf(camera.fov * .5f  * M_PI / 180.0f);
    float t = n * tan_half_fov;
    float r = t * camera.aspect;
    float l = -r;
    float b = -t;

    Eigen::Matrix4f translate_ortho, scale_ortho;
    translate_ortho << 1, 0, 0, -(r + l) / 2.0f,
                       0, 1, 0, -(t + b) / 2.0f,
                       0, 0, 1, -(n + f) / 2.0f,
                       0, 0, 0, 1;
    scale_ortho << 2.0f / (r - l), 0, 0, 0,
                    0, 2.0f / (t - b), 0, 0,
                    0, 0, 2.0f / (n - f), 0,
                    0, 0, 0, 1;
    Eigen::Matrix4f ortho = scale_ortho * translate_ortho;
    Eigen::Matrix4f persp_to_ortho;
    persp_to_ortho << n, 0, 0, 0,
                      0, n, 0, 0,
                      0, 0, n + f, -n * f,
                      0, 0, 1, 0;
    projection = ortho * persp_to_ortho;
}

bool Rasterizer::inside_triangle(float x, float y, const Triangle& t){
    Eigen::Vector3f q = Eigen::Vector3f(x, y, 0);
    Eigen::Vector3f v0 = t.v[0].head<3>();
    Eigen::Vector3f v1 = t.v[1].head<3>();
    Eigen::Vector3f v2 = t.v[2].head<3>();
    Eigen::Vector3f v0v1 = v1 - v0;
    Eigen::Vector3f v1v2 = v2 - v1;
    Eigen::Vector3f v2v0 = v0 - v2;
    Eigen::Vector3f v0q = q - v0;
    Eigen::Vector3f v1q = q - v1;
    Eigen::Vector3f v2q = q - v2;
    Eigen::Vector3f c0 = v0v1.cross(v0q);
    Eigen::Vector3f c1 = v1v2.cross(v1q);
    Eigen::Vector3f c2 = v2v0.cross(v2q);
    return (c0.z() >= 0 && c1.z() >= 0 && c2.z() >= 0) || (c0.z() <= 0 && c1.z() <= 0 && c2.z() <= 0);
}
