#include <iostream>
#include <vector>
#include <cmath>
#include <limits>
#include <conio.h>
#include "tgaimage.h"
#include "model.h"
#include "geometry.h"

const int width  = 800;
const int height = 800;
const int depth  = 255;
constexpr double MY_PI = 3.1415926;
static constexpr float dirs[4][2] = { {0.25, 0.25}, {0.25,0.75}, {0.75, 0.25}, {0.75, 0.75} };


Model *model = NULL;
int *zBuffer = NULL;
Vec3f light(1,1,-1);
Vec3f camera(0,0,3);

// 矩阵转向量
Vec3f m2v(Matrix m) {
    return Vec3f(m[0][0]/m[3][0], m[1][0]/m[3][0], m[2][0]/m[3][0]);
}

// 向量转矩阵
Matrix v2m(Vec3f v) {
    Matrix m(4, 1);
    m[0][0] = v.x;
    m[1][0] = v.y;
    m[2][0] = v.z;
    m[3][0] = 1.f;
    return m;
}

// 相机矩阵
Matrix viewport(int x, int y, int w, int h) {
    Matrix m = Matrix::identity(4);
    m[0][3] = x+w/2.f;
    m[1][3] = y+h/2.f;
    m[2][3] = depth/2.f;

    m[0][0] = w/2.f;
    m[1][1] = h/2.f;
    m[2][2] = depth/2.f;
    return m;
}


// 绘制深度图
void drawZBuffer(TGAImage& image){
    for (int i = 0; i < width; i++) {
        for (int j = 0; j < height; j++) {
            image.set(i, j, TGAColor(zBuffer[i + j * width], 1));
        }
    }
}

// 判断点是否在三角形内部
bool isInTriangle(int x, int y, Vec2i t0, Vec2i t1, Vec2i t2) {
    Vec2i P(x, y);

    Vec2i AB = t1 - t0;
    Vec2i BC = t2 - t1;
    Vec2i CA = t0 - t2;

    Vec2i AP = P - t0;
    Vec2i BP = P - t1;
    Vec2i CP = P - t2;

    return (AB.cross(AP) > 0 && BC.cross(BP) > 0 && CA.cross(CP) > 0) ||
        (AB.cross(AP) < 0 && BC.cross(BP) < 0 && CA.cross(CP) < 0);
}

// MSAA抗锯齿
int MSAA(float x, float y, const Vec2i* v) {
    int cnt = 0;

    for (auto& [dx, dy] : dirs) {
        float i = x + dx;
        float j = y + dy;

        if (isInTriangle(i, j, v[0], v[1], v[2]))
            cnt++;
    }

    return cnt;
}

void triangle(Vec3i* t, Vec2i* uv, TGAImage& image, float intensity, int* zbuffer) {
    Vec3i t0 = t[0], t1 = t[1], t2 = t[2];
    Vec2i uv0 = uv[0], uv1 = uv[1], uv2 = uv[2];
    if (t0.y == t1.y && t0.y == t2.y) return;
    if (t0.y > t1.y) { std::swap(t0, t1); std::swap(uv0, uv1); }
    if (t0.y > t2.y) { std::swap(t0, t2); std::swap(uv0, uv2); }
    if (t1.y > t2.y) { std::swap(t1, t2); std::swap(uv1, uv2); }

    // 扫描线填充
    int total_height = t2.y - t0.y;
    for (int i = 0; i < total_height; i++) {
        bool second_half = i > t1.y - t0.y || t1.y == t0.y;
        int segment_height = second_half ? t2.y - t1.y : t1.y - t0.y;
        float alpha = (float)i / total_height;
        float beta = (float)(i - (second_half ? t1.y - t0.y : 0)) / segment_height; 

        // 计算左右边界点
        Vec3i A = t0 + Vec3f(t2 - t0) * alpha;
        Vec3i B = second_half ? t1 + Vec3f(t2 - t1) * beta : t0 + Vec3f(t1 - t0) * beta;
        Vec2i uvA = uv0 + (uv2 - uv0) * alpha;
        Vec2i uvB = second_half ? uv1 + (uv2 - uv1) * beta : uv0 + (uv1 - uv0) * beta;
        if (A.x > B.x) { std::swap(A, B); std::swap(uvA, uvB); }
        // 水平填充
        for (int j = A.x; j <= B.x; j++) {
            float phi = B.x == A.x ? 1. : (float)(j - A.x) / (float)(B.x - A.x);
            Vec3i   P = Vec3f(A) + Vec3f(B - A) * phi;
            Vec2i uvP = uvA + (uvB - uvA) * phi;
            int idx = P.x + P.y * width;
            // 深度检测
            if (zbuffer[idx] < P.z) {
                zbuffer[idx] = P.z;
                TGAColor color = model->diffuse(uvP);
                image.set(P.x, P.y, TGAColor(color.r * intensity, color.g * intensity, color.b * intensity));
            }
        }
    }
}

// 模型光栅化
void drawModel(Model* model, Matrix& ViewPort, Matrix& Projection, Matrix& ModelView, TGAImage& image) {
    // 模型面数
    int n = model->nfaces();

    for (int i = 0; i < n; i++) {
        std::vector<int> faces = model->face(i);
        Vec3i screen_coords[3];
        Vec3f world_coords[3];
        for (int j = 0; j < 3; j++) {
            Vec3f v = model->vert(faces[j]);
            screen_coords[j] = m2v(ViewPort * Projection * ModelView * v2m(v));
            world_coords[j] = v;

        }
        Vec3f n = (world_coords[2] - world_coords[0]) ^ (world_coords[1] - world_coords[0]);
        n.normalize();
        float intensity = n * light;
        if (intensity > 0) {
            Vec2i uv[3];
            for (int k = 0; k < 3; k++) {
                uv[k] = model->uv(i, k);
            }
            triangle(screen_coords, uv, image, intensity, zBuffer);

        }
    }
}

// 获取模型矩阵
Matrix getModelMatrix(Vec3f eye, Vec3f center, Vec3f up) {
    Vec3f z = (eye - center).normalize();
    Vec3f x = (up ^ z).normalize();
    Vec3f y = (z ^ x).normalize();

    Matrix res = Matrix::identity(4);
    for (int i = 0; i < 3; i++) {
        res[0][i] = x[i];
        res[1][i] = y[i];
        res[2][i] = z[i];
        res[i][3] = -center[i];
    }
    return res;
}

// 移动镜头
Matrix moveModel(Matrix& m, float& rotationAngle, char& rotationType){
    // 获取旋转角度的弧度
    float angle_rad = rotationAngle * MY_PI / 180.f;

    // 旋转矩阵
    Matrix rot = Matrix::identity(4);

    switch (rotationType)
    {
    case 'x':
        rot[1][1] = std::cos(angle_rad);
        rot[1][2] = -std::sin(angle_rad);
        rot[2][1] = std::sin(angle_rad);
        rot[2][2] = std::cos(angle_rad);
        break;
    case 'y':
        rot[0][0] = std::cos(angle_rad);
        rot[0][2] = std::sin(angle_rad);
        rot[2][0] = -std::sin(angle_rad);
        rot[2][2] = std::cos(angle_rad);
        break;
    case 'z':
        rot[0][0] = std::cos(angle_rad);
        rot[0][1] = -std::sin(angle_rad);
        rot[1][0] = std::sin(angle_rad);
        rot[1][1] = std::cos(angle_rad);
        break;
    default:
        break;
    }
    
    m = m * rot;
    return m;
}

// 获取投影矩阵
//Matrix getProjectionMatrix(float eye_fov, float aspect_ratio, float zNear, float zFar) {
//    Matrix projection;
//
//    float angle_rad, top, bottom, left, right, n, f;
//    angle_rad = (eye_fov / 2) * MY_PI / 180.f;
//    top = std::tan(angle_rad) * -zNear;
//    bottom = -top;
//    right = aspect_ratio * top;
//    left = -right;
//    n = zNear;
//    f = zFar;
//
//    Matrix p, m, s;
//    // 投影 projection
//    /*
//    p<< n, 0, 0, 0,
//        0, n, 0, 0,
//        0, 0, n + f, -n * f,
//        0, 0, 1, 0;
//    */
//    p[0][0] = n;
//    p[1][1] = n;
//    p[2][2] = n + f;
//    p[2][3] = -n * f;
//    p[3][2] = 1;
//
//    // 平移 move
//    /*
//    m<< 1, 0, 0, -((right + left) / 2),
//        0, 1, 0, -((top + bottom) / 2),
//        0, 0, 1, -((f + n) / 2),
//        0, 0, 0, 1;
//    */
//    m = Matrix::identity(4);
//    m[0][3] = -((right + left) / 2);
//    m[1][3] = -((top + bottom) / 2);
//    m[2][3] = -((f + n) / 2);
//    
//
//    // 缩放 scale
//    /*
//    p<< 2.f / (right - left), 0, 0, 0,
//        0, 2.f / (top - bottom), 0, 0,
//        0, 0, 2.f / (n - f), 0,
//        0, 0, 0, 1;
//    */
//    s = Matrix::identity(4);
//    s[0][0] = 2.f / (right - left);
//    s[1][1] = 2.f / (top - bottom);
//    s[2][2] = 2.f / (n - f);
//
//    projection = s * m * p;
//
//    return projection;
//}

int main(int argc, char** argv) {
    if (2 == argc) {
        model = new Model(argv[1]);
    }
    else {
        model = new Model("obj/african_head.obj");
    }

    // 设置投影矩阵
    Matrix Projection = Matrix::identity(4);;
    Matrix ViewPort = viewport(width / 8, height / 8, width * 3 / 4, height * 3 / 4);
    Matrix ModelView = getModelMatrix(camera, Vec3f(0, 0, 0), Vec3f(0, 1, 0));
    Projection[3][2] = -1.f / camera.z;

    while (1)
    {
        zBuffer = new int[width * height];
        for (int i = 0; i < width * height; i++) {
            zBuffer[i] = std::numeric_limits<int>::min();
        }
       
        // 模型光栅化
        TGAImage image(width, height, TGAImage::RGB);
        drawModel(model, ViewPort, Projection, ModelView, image);
        image.flip_vertically(); 
        image.write_tga_file("output.tga");

        // 获取zBuffer图像
        TGAImage zbimage(width, height, TGAImage::GRAYSCALE);
        drawZBuffer(zbimage);
        zbimage.flip_vertically();
        zbimage.write_tga_file("zbuffer.tga");

        // 旋转摄像机
        if (_kbhit()) { // 检查是否有按键
            int key = _getch(); // 获取按键
            if (key == 27) break; // ESC 键退出

            float angle = 10;
            char rotation = 'y';
            if (key == 'a')
            {
                moveModel(ModelView, angle, rotation);
            }
            else if (key == 'd')
            {
                angle = -angle;
                moveModel(ModelView, angle, rotation);

            }
            else if (key == 'w')
            {
                rotation = 'x';
                moveModel(ModelView, angle, rotation);
            }
            else if (key == 's')
            {
                angle = -angle;
                rotation = 'x';
                moveModel(ModelView, angle, rotation);

            }
        }
    }
    
    delete model;
    delete[] zBuffer;
    return 0;
}

