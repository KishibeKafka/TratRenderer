
#define STB_IMAGE_WRITE_IMPLEMENTATION

#include <iostream>
#include <Eigen/Dense>

#include "global.h"
#include "rasterizer.h"
#include "obj_loader.h"
#include "stb_image_write.h"

void saveAsPNG(const char* filename, std::vector<Eigen::Vector3f>& data, int width, int height) {
    // 将二维数组转换为连续的RGB(A)数据
    std::vector<unsigned char> imageData(width * height * 4); // RGBA格式
    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            int index = (y * width + x) * 4;
            imageData[index + 0] = static_cast<unsigned char>(data[y * width + x].x() * 255);
            imageData[index + 1] = static_cast<unsigned char>(data[y * width + x].y() * 255);
            imageData[index + 2] = static_cast<unsigned char>(data[y * width + x].z() * 255);
            imageData[index + 3] = 255;
        }
    }
    // 保存PNG
    stbi_write_png(filename, width, height, 4, imageData.data(), width * 4);
}


int main(int argc, char* argv[]) {
    Rasterizer rasterizer(WIDTH, HEIGHT);
    std::string obj_file = "../models/bunny/bunny.obj";
    std::string output_file = "output.png";
    if (argc > 1){
        obj_file = argv[1];
        if (argc > 2) {
            output_file = argv[2];
        }
    } else{
        if (argc == 1) {
            std::cout << "Usage: " << argv[0] << " <obj_file> <output_file>" << std::endl;
            std::cout << "Using default obj file: " << obj_file << std::endl;
            std::cout << "Using default output file: " << output_file << std::endl;
        }
    }
    ObjLoader obj_loader(obj_file);
    obj_loader.load(rasterizer.triangles, rasterizer.camera.positon);

    std::vector<Eigen::Vector3f> rgb_buffer(WIDTH * HEIGHT);

    time_t start_time = time(nullptr);
    std::cout << "Start rendering..." << std::endl;

    rasterizer.transform();
    // Do sth
    rasterizer.rasterize();
    for (int x = 0; x < WIDTH; ++x) {
        for (int y = 0; y < HEIGHT; ++y) {
            Eigen::Vector3f color_vec = rasterizer.get_color_at(x, y);
            rgb_buffer[y * WIDTH + x] = color_vec;
        }
    }

    time_t end_time = time(nullptr);
    std::cout << "Rendering completed in " << difftime(end_time, start_time) << " seconds." << std::endl;

    saveAsPNG(output_file.c_str(), rgb_buffer, WIDTH, HEIGHT);
    std::cout << "Saved rendered image to " << output_file << std::endl;

    return 0;
}