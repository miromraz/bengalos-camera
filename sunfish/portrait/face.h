// Face boxes, frame rotation and temporal tracking. No library dependencies.
#pragma once
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

struct Face {
	float x = 0, y = 0, w = 0, h = 0, score = 0;
	float pts[10] = {}; // right eye, left eye, nose, right and left mouth corner
	int id = 0;
	bool held = false;
};

inline float iou(const Face &a, const Face &b)
{
	float w = std::min(a.x + a.w, b.x + b.w) - std::max(a.x, b.x);
	float h = std::min(a.y + a.h, b.y + b.h) - std::max(a.y, b.y);
	if (w <= 0 || h <= 0)
		return 0;
	return w * h / (a.w * a.h + b.w * b.h - w * h);
}

// `rot` is the clockwise rotation that turns the stored frame upright. Maps a
// normalised upright point to the normalised stored frame.
inline std::pair<float, float> fromUpright(int rot, float u, float v)
{
	switch (rot) {
	case 90: return { v, 1 - u };
	case 180: return { 1 - u, 1 - v };
	case 270: return { 1 - v, u };
	}
	return { u, v };
}

// A detection in an upright image (pixels, uw x uh) to stored-frame pixels (w x h).
inline Face unrotate(const Face &f, int rot, float uw, float uh, float w, float h)
{
	auto map = [&](float x, float y) {
		auto p = fromUpright(rot, x / uw, y / uh);
		return std::make_pair(p.first * w, p.second * h);
	};
	Face r = f;
	auto a = map(f.x, f.y), b = map(f.x + f.w, f.y + f.h);
	r.x = std::min(a.first, b.first);
	r.y = std::min(a.second, b.second);
	r.w = std::abs(b.first - a.first);
	r.h = std::abs(b.second - a.second);
	for (int i = 0; i < 5; i++) {
		auto p = map(f.pts[2 * i], f.pts[2 * i + 1]);
		r.pts[2 * i] = p.first;
		r.pts[2 * i + 1] = p.second;
	}
	return r;
}

// Boxes are smoothed with time constant `tau` and held for `hold` seconds
// after the last detection, so AE and AF do not jump on a missed frame.
class Tracker {
public:
	Tracker(double hold, double tau) : hold_(hold), tau_(tau) {}

	std::vector<Face> update(const std::vector<Face> &det, double now)
	{
		std::vector<bool> used(det.size());
		const float a = tau_ > 0 ? static_cast<float>(1 - std::exp(-(now - last_) / tau_)) : 1;
		for (Track &t : tracks_) {
			int best = -1;
			float overlap = 0.3f;
			for (size_t i = 0; i < det.size(); i++)
				if (!used[i] && iou(t.f, det[i]) > overlap) {
					overlap = iou(t.f, det[i]);
					best = static_cast<int>(i);
				}
			t.f.held = best < 0;
			if (best < 0)
				continue;
			used[best] = true;
			const Face &d = det[best];
			auto mix = [a](float &s, float v) { s += a * (v - s); };
			mix(t.f.x, d.x);
			mix(t.f.y, d.y);
			mix(t.f.w, d.w);
			mix(t.f.h, d.h);
			for (int i = 0; i < 10; i++)
				mix(t.f.pts[i], d.pts[i]);
			t.f.score = d.score;
			t.seen = now;
		}
		for (size_t i = 0; i < det.size(); i++)
			if (!used[i]) {
				Face f = det[i];
				f.id = ++next_;
				tracks_.push_back({ f, now });
			}
		tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
					     [&](const Track &t) { return now - t.seen > hold_; }),
			      tracks_.end());
		last_ = now;
		std::vector<Face> out;
		for (const Track &t : tracks_)
			out.push_back(t.f);
		// Largest and surest first: the app focuses on the first box.
		std::stable_sort(out.begin(), out.end(), [](const Face &l, const Face &r) {
			return l.w * l.h * l.score > r.w * r.h * r.score;
		});
		if (out.size() > 10) // the libcamera IPA meters at most ten
			out.resize(10);
		return out;
	}

private:
	struct Track {
		Face f;
		double seen;
	};
	double hold_, tau_, last_ = 0;
	std::vector<Track> tracks_;
	int next_ = 0;
};
