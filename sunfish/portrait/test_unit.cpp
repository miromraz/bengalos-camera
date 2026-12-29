// Self-checks of the parts that need no model: rotation, tracking, dual-pixel
// depth and rendering, on synthetic data.
#include <cstdio>
#include <random>

#include "bokeh.h"
#include "face.h"

static int failures;
#define CHECK(c, ...) \
	do { \
		if (!(c)) { \
			failures++; \
			printf("FAIL %s:%d %s ", __FILE__, __LINE__, #c); \
			printf(__VA_ARGS__); \
			printf("\n"); \
		} \
	} while (0)

// Random texture made of sinusoids, so that any sub-pixel shift is exact
struct Texture {
	static constexpr int kWaves = 24;
	float fx[kWaves], fy[kWaves], phase[kWaves];
	explicit Texture(unsigned int seed)
	{
		std::mt19937 rng(seed);
		std::uniform_real_distribution<float> f(0.05f, 1.6f), p(0, 6.2832f);
		for (int i = 0; i < kWaves; i++) {
			fx[i] = f(rng);
			fy[i] = f(rng) - 0.8f;
			phase[i] = p(rng);
		}
	}
	float at(float x, int y) const
	{
		float v = 300;
		for (int i = 0; i < kWaves; i++)
			v += 40 * std::sin(fx[i] * x + fy[i] * y + phase[i]);
		return std::max(v, 0.f);
	}
};

// A binned RAW10 PD frame: `disparity(x, y)` in full-frame pixels per view
// position, `contrast` of the scene, Gaussian `noise` per sample.
template<typename F>
static std::vector<uint8_t> pdFrame(F disparity, float contrast, float noise, unsigned int stride = 2528)
{
	Texture tex(1);
	std::mt19937 rng(2);
	std::normal_distribution<float> n(0, noise > 0 ? noise : 1);
	std::vector<uint8_t> out(stride * 378);
	for (int y = 0; y < 378; y++)
		for (int x = 0; x < 2016; x++) {
			const int px = x / 2;
			const float s = disparity(px, y) / kPdColumnPixels;
			// right(x) = left(x - s): the peak of corr(left(x), right(x+d)) is d = s
			const float value = 64 + contrast * tex.at(px - ((x & 1) ? s : 0), y) +
					    (noise > 0 ? n(rng) : 0);
			const int v = std::clamp<int>(std::lround(value), 0, 1023);
			uint8_t *g = &out[y * stride + x / 4 * 5];
			g[x % 4] = v >> 2;
			g[4] |= (v & 3) << (2 * (x % 4));
		}
	return out;
}

static float blockMedian(const DepthGrid &g, int x0, int x1)
{
	Plane select(g.d.w, g.d.h);
	for (int y = 0; y < g.d.h; y++)
		for (int x = x0; x < x1; x++)
			select.at(x, y) = 1;
	const auto m = medianDisparity(g, select);
	return m ? *m : -1000;
}

static void testPd()
{
	// Four vertical bands of known disparity, lit and in dim light
	const float truth[4] = { 0, 0.6f, 1.5f, -3 };
	auto bands = [&](int x, int) { return truth[std::min(3, x / 252)]; };
	for (float noise : { 2.f, 12.f }) {
		const std::vector<uint8_t> f = pdFrame(bands, 1, noise);
		const auto views = pdViews(f.data(), f.size());
		CHECK(views, "size %zu", f.size());
		const DepthGrid g = pdDisparity(*views);
		for (int b = 0; b < 4; b++) {
			const float m = blockMedian(g, b * g.d.w / 4 + 1, (b + 1) * g.d.w / 4 - 1);
			printf("  PD noise %4.1f DN band %d: truth %+.2f px, measured %+.2f px\n", noise, b, truth[b], m);
			CHECK(std::abs(m - truth[b]) < 0.25f, "band %d noise %.0f: %.2f", b, noise, m);
		}
	}
	// A dim scene: little texture against the noise. Fewer blocks are sure, and
	// the median over a region still has to hold.
	{
		const std::vector<uint8_t> f = pdFrame(bands, 0.1f, 6);
		const DepthGrid g = pdDisparity(*pdViews(f.data(), f.size()));
		for (int b = 0; b < 4; b++) {
			const float m = blockMedian(g, b * g.d.w / 4 + 1, (b + 1) * g.d.w / 4 - 1);
			printf("  PD dim, band %d: truth %+.2f px, measured %+.2f px\n", b, truth[b], m);
			CHECK(std::abs(m - truth[b]) < 0.45f, "dim band %d: %.2f", b, m);
		}
		// single blocks: how far one measurement scatters
		double sum = 0, n = 0;
		for (int y = 0; y < g.d.h; y++)
			for (int x = 1; x < g.d.w / 4 - 1; x++)
				if (g.conf.at(x, y) > 0) {
					sum += g.d.at(x, y) * g.d.at(x, y);
					n++;
				}
		printf("  PD dim, one block: rms error %.2f px over %.0f sure blocks\n", std::sqrt(sum / std::max(n, 1.0)), n);
	}
	// Negative control: a black, noisy frame must give no depth at all
	const std::vector<uint8_t> dark = pdFrame(bands, 0, 3);
	const DepthGrid g = pdDisparity(*pdViews(dark.data(), dark.size()));
	float conf = 0;
	for (float c : g.conf.v)
		conf += c;
	Plane all(g.d.w, g.d.h, 1);
	CHECK(!medianDisparity(g, all), "noise gave a depth, total confidence %.2f", conf);
	// Sizes: tight, whole RDI buffer, full resolution; anything else refused
	std::vector<uint8_t> buf(2528 * 1512);
	CHECK(pdViews(buf.data(), 2520 * 378), "tight");
	CHECK(pdViews(buf.data(), 2528 * 1512), "rdi");
	CHECK(pdViews(buf.data(), 5040 * 756), "full");
	CHECK(!pdViews(buf.data(), 2528 * 377), "short");
	CHECK(!pdViews(buf.data(), 0), "empty");
}

static std::vector<uint8_t> texturedImage(int w, int h, unsigned int seed)
{
	std::mt19937 rng(seed);
	std::vector<uint8_t> rgb(static_cast<size_t>(w) * h * 3);
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			const int v = 40 + ((x / 3 + y / 3) & 1) * 90 + static_cast<int>(rng() % 20);
			for (int n = 0; n < 3; n++)
				rgb[(static_cast<size_t>(y) * w + x) * 3 + n] = v;
		}
	return rgb;
}

// Mean squared horizontal difference of green over a column range
static double sharpness(const std::vector<uint8_t> &rgb, int w, int h, int x0, int x1)
{
	double s = 0;
	for (int y = h / 8; y < h * 7 / 8; y++)
		for (int x = x0; x < x1; x++) {
			const int d = rgb[(static_cast<size_t>(y) * w + x + 1) * 3 + 1] -
				      rgb[(static_cast<size_t>(y) * w + x) * 3 + 1];
			s += static_cast<double>(d) * d;
		}
	return s / ((x1 - x0) * (h * 3 / 4));
}

static void testRender()
{
	const int w = 640, h = 480;
	// Five bands, the first the subject's depth, each farther than the last
	const float disparity[5] = { 0, 0.6f, 1.0f, 1.5f, 3.0f };
	Plane defocus(w, h);
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++)
			defocus.at(x, y) = defocusFraction(disparity[x / 128], 0);
	const std::vector<uint8_t> in = texturedImage(w, h, 3);
	std::vector<uint8_t> out = in, alpha(static_cast<size_t>(w) * h, 0);
	renderBokeh(out.data(), w, h, alpha.data(), defocus, 12);
	double s[5];
	for (int b = 0; b < 5; b++) {
		s[b] = sharpness(out, w, h, b * 128 + 32, b * 128 + 96);
		printf("  depth band %d (disparity %.1f): sharpness %.1f\n", b, disparity[b], s[b]);
	}
	CHECK(s[0] > 0.999 * sharpness(in, w, h, 32, 96), "subject depth was blurred");
	for (int b = 1; b < 5; b++)
		CHECK(s[b] < 0.8 * s[b - 1], "band %d not softer: %.1f after %.1f", b, s[b], s[b - 1]);

	// Negative controls: all subject, and no blur, leave the pixels alone
	out = in;
	std::fill(alpha.begin(), alpha.end(), 255);
	renderBokeh(out.data(), w, h, alpha.data(), Plane(w, h, 1), 12);
	CHECK(out == in, "subject changed");
	std::fill(alpha.begin(), alpha.end(), 0);
	renderBokeh(out.data(), w, h, alpha.data(), Plane(w, h, 1), 0);
	CHECK(out == in, "radius 0 changed the image");

	// A flat bright wall stays flat: the highlight curve must not lift it
	std::vector<uint8_t> flat(static_cast<size_t>(w) * h * 3, 240);
	renderBokeh(flat.data(), w, h, alpha.data(), Plane(w, h, 1), 12);
	int lo = 255, hi = 0;
	for (uint8_t v : flat) {
		lo = std::min<int>(lo, v);
		hi = std::max<int>(hi, v);
	}
	CHECK(lo >= 239 && hi <= 241, "flat 240 became %d..%d", lo, hi);

	// A small bright light turns into a disc brighter than a plain average
	std::vector<uint8_t> light(static_cast<size_t>(w) * h * 3, 20);
	for (int y = 236; y < 244; y++)
		for (int x = 316; x < 324; x++)
			for (int n = 0; n < 3; n++)
				light[(static_cast<size_t>(y) * w + x) * 3 + n] = 255;
	renderBokeh(light.data(), w, h, alpha.data(), Plane(w, h, 1), 24);
	const int centre = light[(240 * w + 320) * 3], inside = light[(240 * w + 338) * 3],
		  outside = light[(240 * w + 360) * 3];
	// plain linear average of 64 white pixels in a radius 24 disc is sRGB 67
	printf("  highlight disc: centre %d, near rim %d, outside %d\n", centre, inside, outside);
	CHECK(centre > 80 && inside > 80 && outside <= 22, "no disc bokeh");

	// No halo: a red subject must not tint the background next to it
	std::vector<uint8_t> scene(static_cast<size_t>(w) * h * 3, 60);
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++)
			if (std::hypot(x - 320, y - 240) < 100) {
				uint8_t *p = &scene[(static_cast<size_t>(y) * w + x) * 3];
				p[0] = 250;
				p[1] = p[2] = 10;
				alpha[static_cast<size_t>(y) * w + x] = 255;
			}
	const std::vector<uint8_t> before = scene;
	renderBokeh(scene.data(), w, h, alpha.data(), Plane(w, h, 1), 24);
	int tint = 0, changed = 0;
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			const size_t i = (static_cast<size_t>(y) * w + x) * 3;
			const double r = std::hypot(x - 320, y - 240);
			if (r > 101)
				tint = std::max(tint, scene[i] - scene[i + 1]);
			if (r < 98)
				changed += scene[i] != before[i] || scene[i + 1] != before[i + 1];
		}
	printf("  halo: largest red excess outside the subject %d levels\n", tint);
	CHECK(tint <= 2, "halo %d", tint);
	CHECK(changed == 0, "%d subject pixels changed", changed);
}

static void testGuided()
{
	// A matte whose edge is off by 3 pixels snaps to the edge in the guide
	Plane guide(128, 64), in(128, 64), a, b;
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 128; x++) {
			guide.at(x, y) = x < 64 ? 0.8f : 0.2f;
			in.at(x, y) = x < 67 ? 1 : 0;
		}
	guidedCoefficients(guide, in, 8, 1e-3f, a, b);
	const float left = a.at(62, 32) * guide.at(62, 32) + b.at(62, 32);
	const float right = a.at(65, 32) * guide.at(65, 32) + b.at(65, 32);
	CHECK(left - right > 0.5f, "edge not snapped: %.2f %.2f", left, right);
}

static void testRotation()
{
	// Rotate a 4x3 index image clockwise by hand and compare the mapping
	const int w = 4, h = 3;
	for (int rot : { 0, 90, 180, 270 }) {
		const bool turned = rot % 180;
		const int uw = turned ? h : w, uh = turned ? w : h;
		for (int v = 0; v < uh; v++)
			for (int u = 0; u < uw; u++) {
				int sx = u, sy = v;
				if (rot == 90) { sx = v; sy = h - 1 - u; }
				if (rot == 180) { sx = w - 1 - u; sy = h - 1 - v; }
				if (rot == 270) { sx = w - 1 - v; sy = u; }
				const auto p = fromUpright(rot, (u + 0.5f) / uw, (v + 0.5f) / uh);
				CHECK(static_cast<int>(p.first * w) == sx && static_cast<int>(p.second * h) == sy,
				      "rot %d (%d,%d)", rot, u, v);
			}
	}
	Face f;
	f.x = 30;
	f.y = 40;
	f.w = 10;
	f.h = 20;
	// Portrait phone: 90 degrees, upright 300x400 of a 400x300 frame
	const Face s = unrotate(f, 90, 300, 400, 4032, 3024);
	CHECK(std::abs(s.x - 403.2f) < 0.1f && std::abs(s.y - (1 - 40 / 300.f) * 3024) < 0.1f &&
		      std::abs(s.w - 201.6f) < 0.1f && std::abs(s.h - 100.8f) < 0.1f,
	      "%.1f %.1f %.1f %.1f", s.x, s.y, s.w, s.h);
}

static void testTracker()
{
	Face a;
	a.x = a.y = 100;
	a.w = a.h = 100;
	a.score = 0.9f;
	Tracker t(1.0, 0.25);
	std::vector<Face> out = t.update({ a }, 0);
	CHECK(out.size() == 1 && out[0].x == 100 && !out[0].held && out[0].id == 1, "appear");
	Face moved = a;
	moved.x = 120;
	out = t.update({ moved }, 0.2);
	CHECK(out.size() == 1 && out[0].x > 105 && out[0].x < 115, "smoothed x %.1f", out[0].x);
	out = t.update({}, 0.8);
	CHECK(out.size() == 1 && out[0].held, "held");
	out = t.update({}, 1.3);
	CHECK(out.empty(), "expired");
	std::vector<Face> many;
	for (int i = 0; i < 12; i++) {
		Face f = a;
		f.x = 300.f * i;
		f.w = f.h = 100 + i;
		many.push_back(f);
	}
	out = t.update(many, 2);
	CHECK(out.size() == 10 && out[0].w == 111, "largest first, at most ten");
}

int main()
{
	testRotation();
	testTracker();
	testGuided();
	testPd();
	testRender();
	printf(failures ? "%d FAILED\n" : "all unit checks passed\n", failures);
	return failures != 0;
}
