#ifndef __MODEL_H__
#define __MODEL_H__

#include <vector>
#include "geometry.h"
#include "tgaimage.h"

class Model {
private:
	// 分别存放向量、纹理坐标和法线
	std::vector<std::vector<Vec3i> > faces_;
	// 向量
	std::vector<Vec3f> verts_;
	// 法线
	std::vector<Vec3f> norms_;
	// 纹理坐标
	std::vector<Vec2f> uv_;
	// 纹理
	TGAImage diffusemap_;
	void load_texture(std::string filename, const char *suffix);
public:
	Model(const char *filename);
	~Model();
	int nverts();
	int nfaces();
	Vec3f vert(int i);
	Vec2i uv(int iface, int nvert);
	TGAColor diffuse(Vec2i uv);
	std::vector<int> face(int idx);
};

#endif //__MODEL_H__
