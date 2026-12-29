// sunfish-portrait: subject mask, dual-pixel depth and synthetic bokeh for a JPEG.
#include <chrono>
#include <csetjmp>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <jpeglib.h>
#include <jerror.h>
#include <omp.h>

#include "bokeh.h"
#include "yunet.h"

namespace {

const char *kUsage =
	"usage: sunfish-portrait IN.jpg -o OUT.jpg [--depth PD.raw] [--strength 0..1]\n"
	"  [--models DIR] [--threads N] [--mask MASK.pgm]\n"
	"exit: 0 written, 2 no subject (nothing written), 1 error\n";

struct JpegError {
	jpeg_error_mgr mgr;
	jmp_buf jump;
	bool damaged = false;
};

// Missing or unreadable image data. Harmless warnings, such as padding before
// a marker, do not count.
void jpegWarn(j_common_ptr c, int level)
{
	const int code = c->err->msg_code;
	if (level < 0 && (code == JWRN_JPEG_EOF || code == JWRN_HIT_MARKER ||
			  code == JWRN_HUFF_BAD_CODE || code == JWRN_MUST_RESYNC)) {
		reinterpret_cast<JpegError *>(c->err)->damaged = true;
		c->err->output_message(c);
	}
}

[[noreturn]] void jpegFail(j_common_ptr c)
{
	c->err->output_message(c);
	longjmp(reinterpret_cast<JpegError *>(c->err)->jump, 1);
}

struct Picture {
	int w = 0, h = 0;
	std::vector<uint8_t> rgb;
	std::vector<std::pair<int, std::vector<uint8_t>>> markers;
	int hsamp = 2, vsamp = 2;
	J_COLOR_SPACE space = JCS_YCbCr;
};

struct File {
	FILE *f;
	explicit File(FILE *p) : f(p) {}
	~File() { if (f) fclose(f); }
};

bool decode(const char *path, Picture &pic)
{
	File in(fopen(path, "rb"));
	if (!in.f) {
		perror(path);
		return false;
	}
	jpeg_decompress_struct c;
	JpegError err;
	c.err = jpeg_std_error(&err.mgr);
	err.mgr.error_exit = jpegFail;
	err.mgr.emit_message = jpegWarn;
	if (setjmp(err.jump)) {
		jpeg_destroy_decompress(&c);
		return false;
	}
	jpeg_create_decompress(&c);
	jpeg_stdio_src(&c, in.f);
	for (int m = 0; m < 16; m++)
		jpeg_save_markers(&c, JPEG_APP0 + m, 0xffff);
	jpeg_save_markers(&c, JPEG_COM, 0xffff);
	jpeg_read_header(&c, TRUE);
	if (c.image_width < 64 || c.image_height < 64 || c.image_width > 12000 ||
	    c.image_height > 12000 ||
	    static_cast<uint64_t>(c.image_width) * c.image_height > 64000000) {
		fprintf(stderr, "%s: unsupported size\n", path);
		jpeg_destroy_decompress(&c);
		return false;
	}
	for (jpeg_saved_marker_ptr m = c.marker_list; m; m = m->next)
		pic.markers.emplace_back(m->marker, std::vector<uint8_t>(m->data, m->data + m->data_length));
	pic.space = c.jpeg_color_space;
	if (c.num_components == 3) {
		pic.hsamp = c.comp_info[0].h_samp_factor;
		pic.vsamp = c.comp_info[0].v_samp_factor;
	}
	c.out_color_space = JCS_RGB;
	jpeg_start_decompress(&c);
	pic.w = c.output_width;
	pic.h = c.output_height;
	pic.rgb.resize(static_cast<size_t>(pic.w) * pic.h * 3);
	while (c.output_scanline < c.output_height) {
		JSAMPROW row = &pic.rgb[static_cast<size_t>(c.output_scanline) * pic.w * 3];
		jpeg_read_scanlines(&c, &row, 1);
	}
	jpeg_finish_decompress(&c);
	jpeg_destroy_decompress(&c);
	// A truncated or damaged file decodes with grey areas; do not render it.
	if (err.damaged)
		fprintf(stderr, "%s: damaged JPEG\n", path);
	return !err.damaged;
}

// Written beside the target and renamed, so a failure leaves nothing behind.
bool encode(const std::string &path, const Picture &pic, mode_t mode)
{
	std::string tmp = path + ".XXXXXX";
	const int fd = mkstemp(&tmp[0]);
	if (fd < 0) {
		perror(path.c_str());
		return false;
	}
	FILE *f = fdopen(fd, "wb");
	jpeg_compress_struct c;
	JpegError err;
	c.err = jpeg_std_error(&err.mgr);
	err.mgr.error_exit = jpegFail;
	if (!f || setjmp(err.jump)) {
		if (f)
			fclose(f);
		unlink(tmp.c_str());
		return false;
	}
	jpeg_create_compress(&c);
	jpeg_stdio_dest(&c, f);
	c.image_width = pic.w;
	c.image_height = pic.h;
	c.input_components = 3;
	c.in_color_space = JCS_RGB;
	jpeg_set_defaults(&c);
	jpeg_set_quality(&c, 95, TRUE);
	c.comp_info[0].h_samp_factor = pic.hsamp;
	c.comp_info[0].v_samp_factor = pic.vsamp;
	bool exif = false;
	for (const auto &m : pic.markers)
		exif = exif || m.first == JPEG_APP0 + 1;
	// An Exif file starts with APP1; a JFIF header in front breaks readers.
	c.write_JFIF_header = exif ? FALSE : TRUE;
	jpeg_start_compress(&c, TRUE);
	for (const auto &m : pic.markers) {
		// libjpeg writes its own Adobe marker and, without Exif, JFIF.
		if (m.first == JPEG_APP0 + 14 ||
		    (m.first == JPEG_APP0 && m.second.size() >= 5 && !memcmp(m.second.data(), "JFIF", 5)))
			continue;
		jpeg_write_marker(&c, m.first, m.second.data(), m.second.size());
	}
	while (c.next_scanline < c.image_height) {
		JSAMPROW row = const_cast<uint8_t *>(&pic.rgb[static_cast<size_t>(c.next_scanline) * pic.w * 3]);
		jpeg_write_scanlines(&c, &row, 1);
	}
	jpeg_finish_compress(&c);
	jpeg_destroy_compress(&c);
	const bool ok = !ferror(f) && !fflush(f) && !fsync(fileno(f));
	if (fclose(f) || !ok || chmod(tmp.c_str(), mode) || rename(tmp.c_str(), path.c_str())) {
		perror(path.c_str());
		unlink(tmp.c_str());
		return false;
	}
	return true;
}

// Clockwise rotation that shows the stored pixels upright, from Exif tag 0x0112.
int exifRotation(const Picture &pic)
{
	for (const auto &m : pic.markers) {
		const std::vector<uint8_t> &d = m.second;
		if (m.first != JPEG_APP0 + 1 || d.size() < 14 || memcmp(d.data(), "Exif\0", 6))
			continue;
		const size_t tiff = 6, n = d.size() - tiff;
		const uint8_t *p = d.data() + tiff;
		const bool le = p[0] == 'I';
		auto u16 = [&](size_t o) { return le ? p[o] | p[o + 1] << 8 : p[o] << 8 | p[o + 1]; };
		auto u32 = [&](size_t o) {
			return le ? u16(o) | static_cast<uint32_t>(u16(o + 2)) << 16
				  : static_cast<uint32_t>(u16(o)) << 16 | u16(o + 2);
		};
		const size_t ifd = u32(4);
		if (ifd < 8 || ifd > n - 2)
			continue;
		for (size_t i = 0, count = u16(ifd); i < count; i++) {
			const size_t e = ifd + 2 + 12 * i;
			if (e + 12 > n)
				break;
			if (u16(e) != 0x0112)
				continue;
			switch (u16(e + 8)) { // mirrored values: same turn
			case 3: case 4: return 180;
			case 5: case 6: return 90;
			case 7: case 8: return 270;
			}
			return 0;
		}
	}
	return 0;
}

// Upright copy with the long side `size`, box averaged; dimensions rounded to
// `align`.
struct Small {
	int w, h;
	std::vector<uint8_t> px;
};

Small uprightSmall(const Picture &pic, int rot, int size, int align, bool bgr)
{
	const bool turned = rot == 90 || rot == 270;
	const float sw = turned ? pic.h : pic.w, sh = turned ? pic.w : pic.h;
	const float k = size / std::max(sw, sh);
	Small s;
	s.w = std::max(align, static_cast<int>(std::lround(sw * k / align)) * align);
	s.h = std::max(align, static_cast<int>(std::lround(sh * k / align)) * align);
	s.px.resize(static_cast<size_t>(s.w) * s.h * 3);
	const int box = std::clamp(static_cast<int>(1 / k), 1, 12);
#pragma omp parallel for
	for (int y = 0; y < s.h; y++)
		for (int x = 0; x < s.w; x++) {
			auto p = fromUpright(rot, (x + 0.5f) / s.w, (y + 0.5f) / s.h);
			const int x0 = std::clamp(static_cast<int>(p.first * pic.w) - box / 2, 0, pic.w - box);
			const int y0 = std::clamp(static_cast<int>(p.second * pic.h) - box / 2, 0, pic.h - box);
			int sum[3] = {};
			for (int j = 0; j < box; j++) {
				const uint8_t *row = &pic.rgb[(static_cast<size_t>(y0 + j) * pic.w + x0) * 3];
				for (int i = 0; i < box * 3; i++)
					sum[i % 3] += row[i];
			}
			for (int n = 0; n < 3; n++)
				s.px[(static_cast<size_t>(y) * s.w + x) * 3 + n] = sum[bgr ? 2 - n : n] / (box * box);
		}
	return s;
}

// As the thumbnail of the photo program (sunfish_exif.h, publish() in sunfish_shot.cpp).
std::vector<uint8_t> smallJpeg(Small &s)
{
	jpeg_compress_struct c;
	JpegError err;
	uint8_t *jpeg = nullptr;
	unsigned long size = 0;
	c.err = jpeg_std_error(&err.mgr);
	err.mgr.error_exit = jpegFail;
	if (setjmp(err.jump))
		return {};
	jpeg_create_compress(&c);
	jpeg_mem_dest(&c, &jpeg, &size);
	c.image_width = s.w;
	c.image_height = s.h;
	c.input_components = 3;
	c.in_color_space = JCS_RGB;
	jpeg_set_defaults(&c);
	jpeg_set_quality(&c, 69, TRUE);
	jpeg_start_compress(&c, TRUE);
	while (c.next_scanline < c.image_height) {
		JSAMPROW row = &s.px[static_cast<size_t>(c.next_scanline) * s.w * 3];
		jpeg_write_scanlines(&c, &row, 1);
	}
	jpeg_finish_compress(&c);
	jpeg_destroy_compress(&c);
	const std::vector<uint8_t> out(jpeg, jpeg + size);
	free(jpeg);
	return out;
}

// The Exif block of the photo ends with a small picture, which lacks the effect. Make it again from
// the finished picture. Any other block stays as it is.
void renewThumbnail(Picture &pic)
{
	for (auto &m : pic.markers) {
		std::vector<uint8_t> &d = m.second;
		if (m.first != JPEG_APP0 + 1 || d.size() < 20 || memcmp(d.data(), "Exif\0\0MM", 8))
			continue;
		const size_t tiff = 6, n = d.size() - tiff;
		auto u16 = [&](size_t o) { return o + 2 <= n ? d[tiff + o] << 8 | d[tiff + o + 1] : 0; };
		auto u32 = [&](size_t o) { return static_cast<size_t>(u16(o)) << 16 | u16(o + 2); };
		const size_t first = u32(4), second = u32(first + 2 + 12 * u16(first));
		size_t data = 0, length = 0;
		for (int i = 0; second && i < u16(second); i++) {
			const size_t e = second + 2 + 12 * i;
			if (u16(e) == 0x0201)
				data = u32(e + 8);
			else if (u16(e) == 0x0202)
				length = e + 8;
		}
		if (!length || data < second + 6 + 12 * u16(second) || data + u32(length) != n)
			continue;
		Small s = uprightSmall(pic, 0, std::max(pic.w, pic.h) / 8, 1, false);
		const std::vector<uint8_t> jpeg = smallJpeg(s);
		d.resize(tiff + data);
		if (jpeg.empty() || d.size() + jpeg.size() > 65533) {    // none is better than one without the effect
			memset(&d[tiff + first + 2 + 12 * u16(first)], 0, 4);
			continue;
		}
		d.insert(d.end(), jpeg.begin(), jpeg.end());
		for (int i = 0; i < 4; i++)
			d[tiff + length + i] = jpeg.size() >> (24 - 8 * i);
	}
}

// Keep only the matte regions that carry a face, so other salient things the
// network picked up are blurred with the background.
bool keepFaceRegions(Plane &matte, const std::vector<Face> &faces, int uw, int uh)
{
	const int w = matte.w, h = matte.h;
	std::vector<int> label(w * h), stack;
	std::vector<uint8_t> wanted(1);
	int next = 0;
	for (int start = 0; start < w * h; start++) {
		if (label[start] || matte.v[start] <= 0.5f)
			continue;
		label[start] = ++next;
		stack.push_back(start);
		std::vector<int> member;
		while (!stack.empty()) {
			const int i = stack.back();
			stack.pop_back();
			member.push_back(i);
			const int x = i % w, y = i / w;
			const int nb[4] = { x ? i - 1 : -1, x + 1 < w ? i + 1 : -1, y ? i - w : -1,
					    y + 1 < h ? i + w : -1 };
			for (int j : nb)
				if (j >= 0 && !label[j] && matte.v[j] > 0.5f) {
					label[j] = next;
					stack.push_back(j);
				}
		}
		bool keep = false;
		for (const Face &f : faces) {
			const float fx = f.x * w / uw, fy = f.y * h / uh, fw = f.w * w / uw, fh = f.h * h / uh;
			size_t inside = 0;
			for (int i : member)
				inside += i % w >= fx && i % w < fx + fw && i / w >= fy && i / w < fy + fh;
			keep = keep || inside > 0.25f * fw * fh;
		}
		wanted.push_back(keep);
	}
	// Soft edges up to 6 pixels around a kept region stay.
	Plane support(w, h);
	bool any = false;
	for (int i = 0; i < w * h; i++) {
		support.v[i] = wanted[label[i]];
		any = any || wanted[label[i]];
	}
	for (int pass = 0; pass < 6; pass++) {
		const Plane src = support;
		for (int y = 0; y < h; y++)
			for (int x = 0; x < w; x++)
				support.at(x, y) = std::max({ src.at(x, y), src.clamped(x - 1, y), src.clamped(x + 1, y),
							      src.clamped(x, y - 1), src.clamped(x, y + 1) });
	}
	for (int i = 0; i < w * h; i++)
		matte.v[i] *= support.v[i];
	return any;
}

struct Options {
	const char *in = nullptr, *out = nullptr, *depth = nullptr, *models = nullptr, *mask = nullptr;
	float strength = 0.6f;
	int threads = 2;
};

bool parse(int argc, char **argv, Options &o)
{
	for (int i = 1; i < argc; i++) {
		const std::string k = argv[i];
		const char *v = i + 1 < argc ? argv[i + 1] : nullptr;
		if (k == "-o" && v) o.out = argv[++i];
		else if (k == "--depth" && v) o.depth = argv[++i];
		else if (k == "--models" && v) o.models = argv[++i];
		else if (k == "--mask" && v) o.mask = argv[++i];
		else if (k == "--threads" && v) o.threads = atoi(argv[++i]);
		else if (k == "--strength" && v) {
			char *end;
			o.strength = strtof(argv[++i], &end);
			if (*end || end == argv[i] || !(o.strength >= 0 && o.strength <= 1))
				return false;
		} else if (k[0] != '-' && !o.in) o.in = argv[i];
		else return false;
	}
	return o.in && o.out && o.threads > 0 && o.threads <= 8;
}

bool sameFile(const char *a, const char *b)
{
	struct stat x, y;
	return !stat(a, &x) && !stat(b, &y) && x.st_dev == y.st_dev && x.st_ino == y.st_ino;
}

} // namespace

int portraitMain(int argc, char **argv)
{
	Options o;
	if (!parse(argc, argv, o)) {
		fputs(kUsage, stderr);
		return 1;
	}
	// The original is always kept.
	if (sameFile(o.in, o.out) || (o.mask && sameFile(o.in, o.mask))) {
		fprintf(stderr, "sunfish-portrait: the output must not be the input\n");
		return 1;
	}
	omp_set_num_threads(o.threads);
	auto last = std::chrono::steady_clock::now();
	std::string times;
	auto lap = [&](const char *name) {
		const auto t = std::chrono::steady_clock::now();
		times += std::string(times.empty() ? "" : ",") + "\"" + name + "\":" +
			 std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(t - last).count());
		last = t;
	};

	Picture pic;
	if (!decode(o.in, pic))
		return 1;
	lap("decode");

	std::optional<PdViews> pd;
	if (o.depth) {
		File f(fopen(o.depth, "rb"));
		std::vector<uint8_t> raw(2528 * 1512 + 1);
		const size_t n = f.f ? fread(raw.data(), 1, raw.size(), f.f) : 0;
		pd = pdViews(raw.data(), n);
		if (!pd) {
			fprintf(stderr, "%s: not a PD frame (size %zu)\n", o.depth, n);
			return 1;
		}
		// The PD stream covers the whole 4:3 sensor, in its own orientation.
		if (std::abs(pic.w * 3 - pic.h * 4) > pic.w / 25) {
			fprintf(stderr, "sunfish-portrait: --depth needs a 4:3 landscape frame\n");
			return 1;
		}
	}

	const int rot = exifRotation(pic);
	const std::string dir = modelDir(o.models);
	std::vector<Face> faces;
	Small det = uprightSmall(pic, rot, 640, 2, true);
	{
		ncnn::Net net;
		if (!loadNet(net, dir, "yunet", o.threads)) {
			fprintf(stderr, "sunfish-portrait: cannot load yunet from %s\n", dir.c_str());
			return 1;
		}
		faces = yunet(net, det.px.data(), det.w, det.h, 0.65f);
	}

	// Person matte in the stored orientation, only if there is a face.
	Plane matte;
	bool person = false;
	if (!faces.empty()) {
		ncnn::Net net;
		if (!loadNet(net, dir, "modnet", o.threads)) {
			fprintf(stderr, "sunfish-portrait: cannot load modnet from %s\n", dir.c_str());
			return 1;
		}
		Small s = uprightSmall(pic, rot, 512, 32, false);
		ncnn::Mat in = ncnn::Mat::from_pixels(s.px.data(), ncnn::Mat::PIXEL_RGB, s.w, s.h), out;
		const float mean[3] = { 127.5f, 127.5f, 127.5f };
		const float norm[3] = { 1 / 127.5f, 1 / 127.5f, 1 / 127.5f };
		in.substract_mean_normalize(mean, norm);
		ncnn::Extractor ex = net.create_extractor();
		ex.input("in0", in);
		if (ex.extract("out0", out) || out.w != s.w || out.h != s.h) {
			fprintf(stderr, "sunfish-portrait: matting failed\n");
			return 1;
		}
		Plane up(s.w, s.h);
		for (int y = 0; y < s.h; y++)
			for (int x = 0; x < s.w; x++)
				up.at(x, y) = out.channel(0).row(y)[x];
		person = keepFaceRegions(up, faces, det.w, det.h);
		if (person) {
			const bool turned = rot == 90 || rot == 270;
			matte = Plane(turned ? up.h : up.w, turned ? up.w : up.h);
			// Sample the upright matte back into stored orientation.
			for (int y = 0; y < up.h; y++)
				for (int x = 0; x < up.w; x++) {
					auto p = fromUpright(rot, (x + 0.5f) / up.w, (y + 0.5f) / up.h);
					matte.at(std::min<int>(matte.w - 1, p.first * matte.w),
						 std::min<int>(matte.h - 1, p.second * matte.h)) = up.at(x, y);
				}
		}
	}
	lap("networks");

	// Guide: luma at about a quarter of 12 MP
	const float gk = std::min(1.f, 1008.f / std::max(pic.w, pic.h));
	Plane guide(std::max(32, static_cast<int>(pic.w * gk)), std::max(32, static_cast<int>(pic.h * gk)));
	auto luma = [&](int x, int y) {
		const uint8_t *p = &pic.rgb[(static_cast<size_t>(y) * pic.w + x) * 3];
		return (p[0] * 0.299f + p[1] * 0.587f + p[2] * 0.114f) / 255;
	};
	const int gbox = std::max(1, static_cast<int>(1 / gk));
#pragma omp parallel for
	for (int y = 0; y < guide.h; y++)
		for (int x = 0; x < guide.w; x++) {
			const int x0 = static_cast<int64_t>(x) * pic.w / guide.w;
			const int y0 = static_cast<int64_t>(y) * pic.h / guide.h;
			float s = 0;
			for (int j = 0; j < gbox; j++)
				for (int i = 0; i < gbox; i++)
					s += luma(std::min(pic.w - 1, x0 + i), std::min(pic.h - 1, y0 + j));
			guide.at(x, y) = s / (gbox * gbox);
		}

	// Depth: a blur fraction per guide pixel, 1 everywhere without PD data.
	Plane defocus(guide.w, guide.h, 1);
	const char *depthState = "none";
	float subjectDisparity = 0;
	if (pd) {
		const DepthGrid grid = pdDisparity(*pd);
		// The subject: the matte, or the middle of the frame.
		Plane select(grid.d.w, grid.d.h);
		for (int y = 0; y < select.h; y++)
			for (int x = 0; x < select.w; x++) {
				const float u = (x + 0.5f) / select.w, v = (y + 0.5f) / select.h;
				select.at(x, y) = person ? matte.sample(u, v) > 0.8f
							 : std::abs(u - 0.5f) < 0.12f && std::abs(v - 0.5f) < 0.12f;
			}
		const std::optional<float> subject = medianDisparity(grid, select);
		depthState = "unsure";
		if (subject) {
			depthState = "used";
			subjectDisparity = *subject;
			// Blocks without texture take their neighbours' depth, and the
			// far end where there are none.
			const Plane filled = fillDepth(grid, *subject + 4);
			Plane f(filled.w, filled.h);
			for (size_t i = 0; i < f.v.size(); i++)
				f.v[i] = defocusFraction(filled.v[i], *subject);
			Plane a, b;
			const Plane up = resize(f, guide.w, guide.h);
			guidedCoefficients(guide, up, 12, 1e-3f, a, b);
			for (size_t i = 0; i < defocus.v.size(); i++)
				defocus.v[i] = std::clamp(a.v[i] * guide.v[i] + b.v[i], 0.f, 1.f);
		}
	}

	// Without a person, depth alone can name the subject.
	const bool depthSubject = !person && !strcmp(depthState, "used");
	if (depthSubject) {
		matte = Plane(guide.w, guide.h);
		size_t near = 0, far = 0;
		for (size_t i = 0; i < matte.v.size(); i++) {
			matte.v[i] = 1 - smoothstep(0.f, 0.5f, defocus.v[i]);
			near += matte.v[i] > 0.5f;
			far += defocus.v[i] > 0.5f;
		}
		// Everything at one depth is a flat scene, not a portrait.
		if (near < matte.v.size() / 100 || far < matte.v.size() / 20)
			matte = Plane();
	}
	const char *subjectKind = person ? "person" : depthSubject && matte.w ? "depth" : "none";
	if (!matte.w) {
		printf("{\"subject\":\"none\",\"faces\":%zu,\"depth\":\"%s\",\"written\":false}\n",
		       faces.size(), depthState);
		return 2;
	}

	// Snap the matte to the picture's edges, then apply at full size.
	std::vector<uint8_t> alpha(static_cast<size_t>(pic.w) * pic.h);
	size_t covered = 0;
	{
		const Plane in = resize(matte, guide.w, guide.h);
		Plane a, b;
		guidedCoefficients(guide, in, 8, 1e-3f, a, b);
		// The filter may only move the boundary, not fill or hole regions.
		const Plane soft = boxMean(in, 8);
#pragma omp parallel for reduction(+ : covered)
		for (int y = 0; y < pic.h; y++)
			for (int x = 0; x < pic.w; x++) {
				const float u = (x + 0.5f) / pic.w, v = (y + 0.5f) / pic.h;
				const float s = soft.sample(u, v);
				float q = s;
				if (s > 0.01f && s < 0.99f)
					q = std::clamp(a.sample(u, v) * luma(x, y) + b.sample(u, v), 0.f, 1.f);
				alpha[static_cast<size_t>(y) * pic.w + x] = q * 255 + 0.5f;
				covered += q > 0.5f;
			}
	}
	lap("refine");

	if (o.mask) {
		File f(fopen(o.mask, "wb"));
		if (!f.f || fprintf(f.f, "P5\n%d %d\n255\n", pic.w, pic.h) < 0 ||
		    fwrite(alpha.data(), 1, alpha.size(), f.f) != alpha.size()) {
			perror(o.mask);
			return 1;
		}
	}

	// Disc radius at full strength: 1.4 % of the long side (56 px at 12 MP)
	const float radius = o.strength * 0.014f * std::max(pic.w, pic.h);
	renderBokeh(pic.rgb.data(), pic.w, pic.h, alpha.data(), defocus, radius);
	lap("bokeh");
	renewThumbnail(pic);
	// The copy is as private as the original.
	struct stat st;
	if (!encode(o.out, pic, stat(o.in, &st) ? 0600 : st.st_mode & 0777))
		return 1;
	lap("encode");

	rusage use;
	getrusage(RUSAGE_SELF, &use);
	printf("{\"subject\":\"%s\",\"faces\":%zu,\"depth\":\"%s\",\"subject_disparity\":%.2f,"
	       "\"mask_fraction\":%.3f,\"radius\":%.1f,\"written\":true,\"ms\":{%s},\"peak_rss_mb\":%ld}\n",
	       subjectKind, faces.size(), depthState, subjectDisparity,
	       static_cast<double>(covered) / alpha.size(), radius, times.c_str(), use.ru_maxrss / 1024);
	return 0;
}
