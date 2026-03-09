#define TINYOBJLOADER_IMPLEMENTATION
#include "obj_loader.h"

ObjLoader::ObjLoader(const std::string& filename) : inputfile(filename) {
}

ObjLoader::ObjLoader(const std::string& filename, const std::string& mtl_basedir) : inputfile(filename), mtl_basedir(mtl_basedir) {
}

void cal_face_normal(Triangle& triangle) {
    Eigen::Vector3f edge1 = triangle.v[1].head<3>() - triangle.v[0].head<3>();
    Eigen::Vector3f edge2 = triangle.v[2].head<3>() - triangle.v[0].head<3>();
    Eigen::Vector3f normal = edge1.cross(edge2);
    for (int i = 0; i < 3; ++i) {
        triangle.normal[i] += Eigen::Vector4f(normal.x(), normal.y(), normal.z(), 0.0f);
    }
}

void ObjLoader::load(std::vector<Triangle>& triangles, Eigen::Vector4f& cam_pos) {
    bool ret = tinyobj::LoadObj(&attrib, &shapes, &materials, &err,
            inputfile.c_str(), mtl_basedir.c_str(), true);
    if (!err.empty()) {
    std::cerr << err << std::endl;
    }
    if (!ret) {
    exit(1);
    }
    std::cout << "Loaded " << inputfile << " with " << shapes.size() << " shapes and "
              << materials.size() << " materials." << std::endl;
    // Loop over shapes
    float x_min = std::numeric_limits<float>::infinity();
    float x_max = -std::numeric_limits<float>::infinity();
    float y_min = std::numeric_limits<float>::infinity();
    float y_max = -std::numeric_limits<float>::infinity();
    float z_min = std::numeric_limits<float>::infinity();
    float z_max = -std::numeric_limits<float>::infinity();
    bool has_normal = false;
    for (size_t s = 0; s < shapes.size(); s++) {
        // Loop over faces(polygon)
        size_t index_offset = 0;
        std::cout << "Loaded shape " << shapes[s].name << " with " << shapes[s].mesh.num_face_vertices.size() << " faces." << std::endl;
        for (size_t f = 0; f < shapes[s].mesh.num_face_vertices.size(); f++) {
            size_t fv = size_t(shapes[s].mesh.num_face_vertices[f]);
            if (fv != 3) {
                std::cerr << "Warning: Face with " << fv << " vertices is not a triangle. Skipping." << std::endl;
                index_offset += fv;
                continue;
            }
            Triangle triangle;
            triangle.normal[0] = Eigen::Vector4f(0.0f, 0.0f, 0.0f, 0.0f);
            triangle.normal[1] = Eigen::Vector4f(0.0f, 0.0f, 0.0f, 0.0f);
            triangle.normal[2] = Eigen::Vector4f(0.0f, 0.0f, 0.0f, 0.0f);
            // Loop over vertices in the face.
            for (size_t v = 0; v < fv; v++) {
                // access to vertex
                tinyobj::index_t idx = shapes[s].mesh.indices[index_offset + v];

                float vx = attrib.vertices[3*size_t(idx.vertex_index)+0];
                float vy = attrib.vertices[3*size_t(idx.vertex_index)+1];
                float vz = attrib.vertices[3*size_t(idx.vertex_index)+2];
                x_min = std::min(x_min, vx);
                x_max = std::max(x_max, vx);
                y_min = std::min(y_min, vy);
                y_max = std::max(y_max, vy);
                z_min = std::min(z_min, vz);
                z_max = std::max(z_max, vz);

                // Check if `normal_index` is zero or positive. negative = no normal data
                if (idx.normal_index >= 0) {
                    float nx = attrib.normals[3*size_t(idx.normal_index)+0];
                    float ny = attrib.normals[3*size_t(idx.normal_index)+1];
                    float nz = attrib.normals[3*size_t(idx.normal_index)+2];
                    triangle.normal[v] = Eigen::Vector4f(nx, ny, nz, 0.0f).normalized();
                    has_normal = true;
                }

                // Check if `texcoord_index` is zero or positive. negative = no texcoord data
                if (idx.texcoord_index >= 0) {
                    float tx = attrib.texcoords[2*size_t(idx.texcoord_index)+0];
                    float ty = attrib.texcoords[2*size_t(idx.texcoord_index)+1];
                }
                // Optional: vertex colors
                // tinyobj::real_t red   = attrib.colors[3*size_t(idx.vertex_index)+0];
                // tinyobj::real_t green = attrib.colors[3*size_t(idx.vertex_index)+1];
                // tinyobj::real_t blue  = attrib.colors[3*size_t(idx.vertex_index)+2];
                triangle.v[v] = Eigen::Vector4f(vx, vy, vz, 1.0f);
            }
            index_offset += fv;
            triangle.color = Eigen::Vector3f(0.0f, 0.0f, 0.0f);
            if (!has_normal){
                // Compute face normal
                cal_face_normal(triangle);
            }

            triangles.push_back(triangle);

            // per-face material
            shapes[s].mesh.material_ids[f];
        }
    }
    for (auto& triangle : triangles) {
        for (int i = 0; i < 3; ++i) {
            triangle.normal[i].normalize();
        }
    }
    std::cout << "Loaded triangles: " << triangles.size() << std::endl;
    // std::cout << "Bounding box: x[" << x_min << ", " << x_max << "], y[" << y_min << ", " << y_max << "], z[" << z_min << ", " << z_max << "]" << std::endl;
    Eigen::Vector3f center((x_min + x_max) / 2.0f, (y_min + y_max) / 2.0f, (z_min + z_max) / 2.0f);
    float radius = std::max({x_max - x_min, y_max - y_min, z_max - z_min}) / 2.0f;
    cam_pos = Eigen::Vector4f(center.x() + radius * 2.0f, center.y(), center.z(), 1.0f);
}