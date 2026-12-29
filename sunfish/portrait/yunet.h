// YuNet face detector (opencv_zoo, MIT) on ncnn, and model loading.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

#include <net.h>

#include "face.h"

inline std::string modelDir(const char *arg)
{
	if (arg)
		return arg;
	const char *env = std::getenv("SUNFISH_PORTRAIT_MODELS");
	return env ? env : "/usr/share/sunfish-portrait";
}

inline bool loadNet(ncnn::Net &net, const std::string &dir, const char *name, int threads)
{
	net.opt.num_threads = threads;
	const std::string base = dir + "/" + name + ".ncnn.";
	return !net.load_param((base + "param").c_str()) && !net.load_model((base + "bin").c_str());
}

// Faces in an upright, packed BGR image, in its pixels.
inline std::vector<Face> yunet(const ncnn::Net &net, const uint8_t *bgr, int w, int h,
			       float threshold)
{
	const int pw = (w + 31) / 32 * 32, ph = (h + 31) / 32 * 32;
	ncnn::Mat img = ncnn::Mat::from_pixels(bgr, ncnn::Mat::PIXEL_BGR, w, h), in;
	ncnn::copy_make_border(img, in, 0, ph - h, 0, pw - w, ncnn::BORDER_CONSTANT, 0.f);
	ncnn::Extractor ex = net.create_extractor();
	ex.input("in0", in);

	std::vector<Face> all;
	for (int level = 0; level < 3; level++) {
		const int stride = 8 << level, cols = pw / stride, rows = ph / stride;
		// out0-2 class, out3-5 objectness, out6-8 box, out9-11 landmarks
		ncnn::Mat cls, obj, box, kps;
		auto get = [&](int i, ncnn::Mat &m) {
			return !ex.extract(("out" + std::to_string(i)).c_str(), m) &&
			       m.h == cols * rows;
		};
		if (!get(level, cls) || !get(3 + level, obj) || !get(6 + level, box) ||
		    !get(9 + level, kps))
			return {};
		for (int i = 0; i < cols * rows; i++) {
			const float c = std::min(std::max(cls.row(i)[0], 0.f), 1.f);
			const float o = std::min(std::max(obj.row(i)[0], 0.f), 1.f);
			const float score = std::sqrt(c * o);
			if (score < threshold)
				continue;
			const float *b = box.row(i), *k = kps.row(i);
			const float col = i % cols, row = i / cols;
			Face f;
			f.w = std::exp(b[2]) * stride;
			f.h = std::exp(b[3]) * stride;
			f.x = (col + b[0]) * stride - f.w / 2;
			f.y = (row + b[1]) * stride - f.h / 2;
			for (int n = 0; n < 5; n++) {
				f.pts[2 * n] = (k[2 * n] + col) * stride;
				f.pts[2 * n + 1] = (k[2 * n + 1] + row) * stride;
			}
			f.score = score;
			all.push_back(f);
		}
	}
	std::sort(all.begin(), all.end(), [](const Face &a, const Face &b) { return a.score > b.score; });
	std::vector<Face> out;
	for (const Face &f : all) {
		bool keep = true;
		for (const Face &k : out)
			keep = keep && iou(f, k) < 0.3f;
		if (keep)
			out.push_back(f);
	}
	return out;
}
