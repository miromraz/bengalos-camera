// Dual-pixel depth, edge-aware refinement and disc bokeh. No library dependencies.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

struct Plane {
	int w = 0, h = 0;
	std::vector<float> v;
	Plane() = default;
	Plane(int width, int height, float value = 0)
		: w(width), h(height), v(static_cast<size_t>(width) * height, value) {}
	float &at(int x, int y) { return v[static_cast<size_t>(y) * w + x]; }
	float at(int x, int y) const { return v[static_cast<size_t>(y) * w + x]; }
	float clamped(int x, int y) const
	{
		return at(std::clamp(x, 0, w - 1), std::clamp(y, 0, h - 1));
	}
	// Bilinear, at a normalised position
	float sample(float u, float t) const
	{
		const float x = std::clamp(u * w - 0.5f, 0.f, w - 1.f);
		const float y = std::clamp(t * h - 0.5f, 0.f, h - 1.f);
		const int x0 = x, y0 = y, x1 = std::min(x0 + 1, w - 1), y1 = std::min(y0 + 1, h - 1);
		const float fx = x - x0, fy = y - y0;
		return (at(x0, y0) * (1 - fx) + at(x1, y0) * fx) * (1 - fy) +
		       (at(x0, y1) * (1 - fx) + at(x1, y1) * fx) * fy;
	}
};

inline Plane resize(const Plane &p, int w, int h)
{
	Plane out(w, h);
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++)
			out.at(x, y) = p.sample((x + 0.5f) / w, (y + 0.5f) / h);
	return out;
}

inline float smoothstep(float a, float b, float x)
{
	const float t = std::clamp((x - a) / (b - a), 0.f, 1.f);
	return t * t * (3 - 2 * t);
}

// Mean over a (2r+1) square, edges repeated
inline Plane boxMean(const Plane &p, int r)
{
	Plane tmp(p.w, p.h), out(p.w, p.h);
	const float n = 2 * r + 1;
	for (int y = 0; y < p.h; y++) {
		double s = 0;
		for (int i = -r; i <= r; i++)
			s += p.clamped(i, y);
		for (int x = 0; x < p.w; x++) {
			tmp.at(x, y) = s / n;
			s += p.clamped(x + r + 1, y) - p.clamped(x - r, y);
		}
	}
	for (int x = 0; x < p.w; x++) {
		double s = 0;
		for (int i = -r; i <= r; i++)
			s += tmp.clamped(x, i);
		for (int y = 0; y < p.h; y++) {
			out.at(x, y) = s / n;
			s += tmp.clamped(x, y + r + 1) - tmp.clamped(x, y - r);
		}
	}
	return out;
}

// Guided filter (He et al.): the output is a*guide + b. Returning the smoothed
// a and b lets the caller apply them to a larger guide (fast guided filter).
inline void guidedCoefficients(const Plane &guide, const Plane &in, int r, float eps,
			       Plane &a, Plane &b)
{
	Plane ii(guide.w, guide.h), ip(guide.w, guide.h);
	for (size_t i = 0; i < guide.v.size(); i++) {
		ii.v[i] = guide.v[i] * guide.v[i];
		ip.v[i] = guide.v[i] * in.v[i];
	}
	const Plane mi = boxMean(guide, r), mp = boxMean(in, r);
	const Plane mii = boxMean(ii, r), mip = boxMean(ip, r);
	a = Plane(guide.w, guide.h);
	b = Plane(guide.w, guide.h);
	for (size_t i = 0; i < guide.v.size(); i++) {
		const float var = mii.v[i] - mi.v[i] * mi.v[i];
		const float cov = mip.v[i] - mi.v[i] * mp.v[i];
		a.v[i] = cov / (std::max(var, 0.f) + eps);
		b.v[i] = mp.v[i] - a.v[i] * mi.v[i];
	}
	a = boxMean(a, r);
	b = boxMean(b, r);
}

/* ---- Dual-pixel depth -------------------------------------------------- */

// The two half-aperture views of the IMX363 PD stream. One column of a view
// covers 4 pixels of the 4032-wide frame, one row 8.
struct PdViews {
	Plane left, right;
};
constexpr float kPdColumnPixels = 4.0f;

// RAW10 CSI-2 packed PD frame with left and right samples alternating in a
// row: 2016x378 (binned, rows of 2520 or 2528 bytes, or the whole 1512-row RDI
// buffer), or 4032x756 (full resolution, binned here to the same grid).
inline std::optional<PdViews> pdViews(const uint8_t *data, size_t size)
{
	size_t stride;
	int rows = 378, bin = 1;
	if (size == 2520u * 378 || size == 2528u * 378)
		stride = size / 378;
	else if (size == 2528u * 1512)
		stride = 2528;
	else if (size == 5040u * 756) {
		stride = 5040;
		rows = 756;
		bin = 2;
	} else
		return std::nullopt;

	constexpr int w = 1008, h = 378;
	PdViews out{ Plane(w, h), Plane(w, h) };
	for (int y = 0; y < rows; y++) {
		const uint8_t *row = data + y * stride;
		for (int x = 0; x < w * 2 * bin; x++) {
			const uint8_t *g = row + x / 4 * 5;
			const int v = (g[x % 4] << 2) | ((g[4] >> (2 * (x % 4))) & 3);
			Plane &view = x & 1 ? out.right : out.left;
			view.at(x / 2 / bin, y / bin) += static_cast<float>(v - 64) / (bin * bin);
		}
	}
	return out;
}

// Disparity per block, in pixels of the 4032-wide frame, with a weight 0..1.
struct DepthGrid {
	Plane d, conf;
};

// Normalised correlation of the horizontal gradients of the two views, so that
// the lens shading difference between the halves matters little. 32x16 view
// pixels (128x128 frame pixels) per block, half overlapping. The views are
// low-passed first: the parabola through the three best shifts is then nearly
// unbiased, and the useful disparities are a fraction of a view column.
inline DepthGrid pdDisparity(const PdViews &views)
{
	constexpr int bw = 32, bh = 16, sx = 16, sy = 8, range = 8;
	const int w = views.left.w, h = views.left.h;
	auto prepare = [&](const Plane &in) {
		Plane s = in;
		for (int pass = 0; pass < 3; pass++) {
			const Plane src = s;
			for (int y = 0; y < h; y++)
				for (int x = 0; x < w; x++)
					s.at(x, y) = (src.clamped(x - 1, y) + 2 * src.at(x, y) + src.clamped(x + 1, y)) / 4;
		}
		Plane g(w, h);
		for (int y = 0; y < h; y++)
			for (int x = 0; x < w; x++)
				g.at(x, y) = s.clamped(x + 1, y) - s.clamped(x - 1, y);
		return g;
	};
	const Plane gl = prepare(views.left), gr = prepare(views.right);
	const int gw = (w - bw) / sx + 1, gh = (h - bh) / sy + 1;
	DepthGrid out{ Plane(gw, gh), Plane(gw, gh) };
#pragma omp parallel for
	for (int by = 0; by < gh; by++)
		for (int bx = 0; bx < gw; bx++) {
			float c[2 * range + 1];
			int best = 0;
			for (int s = -range; s <= range; s++) {
				float ab = 0, aa = 0, bb = 0;
				for (int y = by * sy; y < by * sy + bh; y++)
					for (int x = bx * sx; x < bx * sx + bw; x++) {
						const float a = gl.at(x, y), b = gr.clamped(x + s, y);
						ab += a * b;
						aa += a * a;
						bb += b * b;
					}
				c[s + range] = ab / std::sqrt(aa * bb + 1e-6f);
				if (c[s + range] > c[best])
					best = s + range;
			}
			// A peak on the search edge is not a measurement.
			if (best == 0 || best == 2 * range)
				continue;
			const float l = c[best - 1], m = c[best], r = c[best + 1];
			const float den = l - 2 * m + r;
			const float delta = den < 0 ? 0.5f * (l - r) / den : 0;
			out.d.at(bx, by) = (best - range + delta) * kPdColumnPixels;
			// Noise alone correlates near 0.1 over 512 samples.
			out.conf.at(bx, by) = smoothstep(0.35f, 0.8f, m);
		}
	return out;
}

// Confidence-weighted median of the disparity where `select` (grid sized) > 0.5.
inline std::optional<float> medianDisparity(const DepthGrid &g, const Plane &select)
{
	std::vector<std::pair<float, float>> s;
	float total = 0;
	for (size_t i = 0; i < g.d.v.size(); i++)
		if (select.v[i] > 0.5f && g.conf.v[i] > 0) {
			s.emplace_back(g.d.v[i], g.conf.v[i]);
			total += g.conf.v[i];
		}
	if (total < 4) // less than four sure blocks say nothing
		return std::nullopt;
	std::sort(s.begin(), s.end());
	float acc = 0;
	for (const auto &p : s)
		if ((acc += p.second) >= total / 2)
			return p.first;
	return s.back().first;
}

// Fill and smooth the grid by normalised convolution, widening until every
// block has a value. Blocks with no sure neighbour anywhere get `fallback`.
inline Plane fillDepth(const DepthGrid &g, float fallback)
{
	Plane out(g.d.w, g.d.h, fallback);
	std::vector<bool> done(out.v.size());
	Plane dc(g.d.w, g.d.h);
	for (size_t i = 0; i < dc.v.size(); i++)
		dc.v[i] = g.d.v[i] * g.conf.v[i];
	for (int r = 1; r <= 32; r *= 2) {
		const Plane num = boxMean(dc, r), den = boxMean(g.conf, r);
		for (size_t i = 0; i < out.v.size(); i++)
			if (!done[i] && den.v[i] > 0.05f) {
				out.v[i] = num.v[i] / den.v[i];
				done[i] = true;
			}
	}
	return out;
}

// Blur fraction of a background point, 0 at the subject's depth, rising with
// the disparity difference. Use a two-pixel disparity range.
inline float defocusFraction(float disparity, float subject)
{
	return std::clamp((std::abs(disparity - subject) - 0.3f) / (2.0f - 0.3f), 0.f, 1.f);
}

/* ---- Rendering --------------------------------------------------------- */

inline const float *srgbTable()
{
	static const std::vector<float> t = [] {
		std::vector<float> v(256);
		for (int i = 0; i < 256; i++) {
			const float c = i / 255.f;
			v[i] = c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
		}
		return v;
	}();
	return t.data();
}

inline uint8_t toSrgb(float linear)
{
	static const std::vector<uint8_t> t = [] {
		std::vector<uint8_t> v(16385);
		for (int i = 0; i <= 16384; i++) {
			const float c = i / 16384.f;
			const float s = c <= 0.0031308f ? c * 12.92f : 1.055f * std::pow(c, 1 / 2.4f) - 0.055f;
			v[i] = static_cast<uint8_t>(s * 255 + 0.5f);
		}
		return v;
	}();
	return t[static_cast<int>(std::clamp(linear, 0.f, 1.f) * 16384 + 0.5f)];
}

// Clipped highlights carry more light than they show. Blurring in this space
// keeps them as visible discs; flat areas come back unchanged.
constexpr float kHighlight = 0.75f;

// Blur `rgb` (w*h*3, sRGB) behind the subject. `alpha` (w*h) is 255 on the
// subject. `defocus` is the blur fraction 0..1 at any size over the same field.
// `radius` is the disc radius in pixels at fraction 1.
inline void renderBokeh(uint8_t *rgb, int w, int h, const uint8_t *alpha,
			const Plane &defocus, float radius)
{
	const float *lin = srgbTable();
	const int hw = (w + 1) / 2, hh = (h + 1) / 2;
	// Fixed point keeps the row prefix sums exact: expanded values reach 4.
	constexpr float kScale = 16000.f;

	// Source weight: subject pixels, and a margin around them, must not
	// spread into the background, which would draw a halo.
	Plane subject(hw, hh);
	for (int y = 0; y < hh; y++)
		for (int x = 0; x < hw; x++) {
			int m = 0;
			for (int j = 0; j < 2; j++)
				for (int i = 0; i < 2; i++)
					m = std::max<int>(m, alpha[static_cast<size_t>(std::min(h - 1, 2 * y + j)) * w +
								   std::min(w - 1, 2 * x + i)]);
			subject.at(x, y) = m / 255.f;
		}
	Plane grown = subject;
	for (int pass = 0; pass < 2; pass++) {
		const Plane src = grown;
		for (int y = 0; y < hh; y++)
			for (int x = 0; x < hw; x++)
				grown.at(x, y) = std::max({ src.at(x, y), src.clamped(x - 1, y), src.clamped(x + 1, y),
							    src.clamped(x, y - 1), src.clamped(x, y + 1) });
	}

	// prefix[y][x] = sums of (r, g, b, weight) left of x
	const size_t pitch = static_cast<size_t>(hw + 1) * 4;
	std::vector<uint32_t> prefix(pitch * hh);
#pragma omp parallel for
	for (int y = 0; y < hh; y++) {
		uint32_t *row = &prefix[pitch * y];
		for (int x = 0; x < hw; x++) {
			float c[3] = {};
			for (int j = 0; j < 2; j++)
				for (int i = 0; i < 2; i++) {
					const uint8_t *p = rgb + (static_cast<size_t>(std::min(h - 1, 2 * y + j)) * w +
								  std::min(w - 1, 2 * x + i)) * 3;
					const float v[3] = { lin[p[0]], lin[p[1]], lin[p[2]] };
					const float up = 1 / (1 - kHighlight * std::max({ v[0], v[1], v[2] }));
					for (int n = 0; n < 3; n++)
						c[n] += v[n] * up / 4;
				}
			const float k = 1 - smoothstep(0.05f, 0.6f, grown.at(x, y));
			const uint32_t wq = static_cast<uint32_t>(k * 255 + 0.5f);
			for (int n = 0; n < 3; n++)
				row[(x + 1) * 4 + n] = row[x * 4 + n] +
						       static_cast<uint32_t>(c[n] * kScale * wq / 255 + 0.5f);
			row[(x + 1) * 4 + 3] = row[x * 4 + 3] + wq;
		}
	}

	// Disc gather with the radius of the target pixel. Half row widths are
	// tabulated in quarter-pixel radius steps.
	std::vector<std::vector<int>> disc(static_cast<size_t>(radius * 2) + 2);
	for (size_t key = 0; key < disc.size(); key++) {
		const float r = key / 4.f;
		for (int dy = 0; dy <= static_cast<int>(r + 0.5f); dy++)
			disc[key].push_back(std::sqrt(std::max((r + 0.5f) * (r + 0.5f) - dy * dy, 0.f)));
	}
	std::vector<float> blurred(static_cast<size_t>(hw) * hh * 3);
	std::vector<uint8_t> have(static_cast<size_t>(hw) * hh);
#pragma omp parallel for schedule(dynamic, 8)
	for (int y = 0; y < hh; y++)
		for (int x = 0; x < hw; x++) {
			const float r = radius * defocus.sample((x + 0.5f) / hw, (y + 0.5f) / hh) / 2;
			if (r <= 0)
				continue;
			const std::vector<int> &halves = disc[std::min(disc.size() - 1, static_cast<size_t>(r * 4 + 0.5f))];
			const int ri = halves.size() - 1;
			uint64_t s[4] = {};
			for (int dy = -ri; dy <= ri; dy++) {
				const int yy = y + dy;
				if (yy < 0 || yy >= hh)
					continue;
				const int half = halves[std::abs(dy)];
				const uint32_t *row = &prefix[pitch * yy];
				const int a = std::max(0, x - half) * 4, b = (std::min(hw - 1, x + half) + 1) * 4;
				for (int n = 0; n < 4; n++)
					s[n] += row[b + n] - row[a + n];
			}
			if (!s[3])
				continue;
			float m[3];
			for (int n = 0; n < 3; n++)
				m[n] = s[n] * 255.f / (s[3] * kScale);
			const float down = 1 / (1 + kHighlight * std::max({ m[0], m[1], m[2] }));
			const size_t i = static_cast<size_t>(y) * hw + x;
			for (int n = 0; n < 3; n++)
				blurred[i * 3 + n] = m[n] * down;
			have[i] = 1;
		}

#pragma omp parallel for
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			const float a = smoothstep(0.05f, 0.95f, alpha[static_cast<size_t>(y) * w + x] / 255.f);
			if (a >= 1)
				continue;
			// Below a 4 pixel radius the half-size image is softer than
			// asked, so fade in from the original.
			const float t = smoothstep(0.f, 4.f, radius * defocus.sample((x + 0.5f) / w, (y + 0.5f) / h));
			if (t <= 0)
				continue;
			const float fx = std::clamp((x - 0.5f) / 2, 0.f, hw - 1.f);
			const float fy = std::clamp((y - 0.5f) / 2, 0.f, hh - 1.f);
			const int x0 = fx, y0 = fy;
			float sum[3] = {}, total = 0;
			for (int j = 0; j < 2; j++)
				for (int i = 0; i < 2; i++) {
					const int xx = std::min(x0 + i, hw - 1), yy = std::min(y0 + j, hh - 1);
					const size_t k = static_cast<size_t>(yy) * hw + xx;
					const float q = (i ? fx - x0 : 1 - (fx - x0)) * (j ? fy - y0 : 1 - (fy - y0));
					if (!have[k] || q <= 0)
						continue;
					for (int n = 0; n < 3; n++)
						sum[n] += q * blurred[k * 3 + n];
					total += q;
				}
			if (total <= 0)
				continue;
			uint8_t *p = rgb + (static_cast<size_t>(y) * w + x) * 3;
			const float mix = (1 - a) * t;
			for (int n = 0; n < 3; n++)
				p[n] = toSrgb(lin[p[n]] * (1 - mix) + sum[n] / total * mix);
		}
}
