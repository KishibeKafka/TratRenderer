#ifndef OBJ_LOADER_H_
#define OBJ_LOADER_H_
#include "tiny_obj_loader.h"
#include "triangle.h"
#include <iostream>
#include <string>
#include <vector>

class ObjLoader{
public:
    ObjLoader(const std::string& filename);
    ObjLoader(const std::string& filename, const std::string& mtl_basedir);
    ~ObjLoader() = default;
    std::string inputfile = "cornell_box.obj";
    std::string mtl_basedir = "cornell_box/";
    tinyobj::attrib_t attrib;
    std::vector<tinyobj::shape_t> shapes;
    std::vector<tinyobj::material_t> materials;
    std::string err;

    void load(std::vector<Triangle>& triangles, Eigen::Vector4f& cam_pos);
};

#endif