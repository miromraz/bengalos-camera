// sunfish-faces: NV12 or GRAY frames in, one JSON line of faces per processed frame.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

#include "yunet.h"

namespace {

const char *kUsage =
	"usage: sunfish-faces --width W --height H [--stride S] [--format nv12|gray]\n"
	"  [--crop X,Y,W,H]      sensor rectangle the frame covers (default: the frame)\n"
	"  [--rotate auto|0|90|180|270]  clockwise turn that makes the frame upright (auto)\n"
	"  [--hz N]              detections per second, 0 = every frame (5)\n"
	"  [--hold S] [--smooth S] [--score 0..1] [--size N] [--models DIR]\n"
	"  [--shm PATH]          read a seqlocked frame file instead of stdin\n"
	"  [--count N]           exit after N processed frames\n";

struct Options {
	int width = 0, height = 0, stride = 0, size = 320, rotate = -1, count = 0;
	bool gray = false;
	float crop[4] = { 0, 0, 0, 0 };
	double hz = 5, hold = 1.0, smooth = 0.25, score = 0.7;
	const char *models = nullptr, *shm = nullptr;
};

bool parse(int argc, char **argv, Options &o)
{
	for (int i = 1; i < argc; i += 2) {
		const std::string k = argv[i];
		if (i + 1 >= argc)
			return false;
		const char *v = argv[i + 1];
		if (k == "--width") o.width = atoi(v);
		else if (k == "--height") o.height = atoi(v);
		else if (k == "--stride") o.stride = atoi(v);
		else if (k == "--size") o.size = atoi(v);
		else if (k == "--count") o.count = atoi(v);
		else if (k == "--hz") o.hz = atof(v);
		else if (k == "--hold") o.hold = atof(v);
		else if (k == "--smooth") o.smooth = atof(v);
		else if (k == "--score") o.score = atof(v);
		else if (k == "--models") o.models = v;
		else if (k == "--shm") o.shm = v;
		else if (k == "--format" && (!strcmp(v, "nv12") || !strcmp(v, "gray")))
			o.gray = !strcmp(v, "gray");
		else if (k == "--rotate" && !strcmp(v, "auto")) o.rotate = -1;
		else if (k == "--rotate") {
			o.rotate = atoi(v);
			if (o.rotate != 0 && o.rotate != 90 && o.rotate != 180 && o.rotate != 270)
				return false;
		} else if (k == "--crop") {
			if (sscanf(v, "%f,%f,%f,%f", &o.crop[0], &o.crop[1], &o.crop[2], &o.crop[3]) != 4 ||
			    !(o.crop[2] > 0 && o.crop[3] > 0))
				return false;
		} else
			return false;
	}
	if (!o.stride)
		o.stride = o.width;
	if (!(o.crop[2] > 0)) {
		o.crop[2] = o.width;
		o.crop[3] = o.height;
	}
	return o.width >= 64 && o.height >= 64 && o.width <= 8192 && o.height <= 8192 &&
	       o.stride >= o.width && o.stride <= 32768 && o.width % 2 == 0 && o.height % 2 == 0 &&
	       o.size >= 128 && o.size <= 1280 && o.hz >= 0;
}

// Upright BGR at detector size: a box average per output pixel, which also
// takes down noise, then a gain for dark frames.
std::vector<uint8_t> upright(const uint8_t *frame, const Options &o, int rot, int &uw, int &uh)
{
	const bool turned = rot == 90 || rot == 270;
	const float srcW = turned ? o.height : o.width, srcH = turned ? o.width : o.height;
	const float scale = std::min(1.f, o.size / std::max(srcW, srcH));
	uw = std::max(32, static_cast<int>(srcW * scale + 0.5f));
	uh = std::max(32, static_cast<int>(srcH * scale + 0.5f));
	const int k = std::min(8, std::max(1, static_cast<int>(1 / scale + 0.5f)));
	const uint8_t *uv = frame + static_cast<size_t>(o.stride) * o.height;
	std::vector<uint8_t> out(uw * uh * 3);
	unsigned long sum = 0;
	for (int v = 0; v < uh; v++)
		for (int u = 0; u < uw; u++) {
			auto p = fromUpright(rot, (u + 0.5f) / uw, (v + 0.5f) / uh);
			const int cx = p.first * o.width, cy = p.second * o.height;
			const int x0 = std::max(0, std::min(o.width - k, cx - k / 2));
			const int y0 = std::max(0, std::min(o.height - k, cy - k / 2));
			int y = 0;
			for (int j = 0; j < k; j++)
				for (int i = 0; i < k; i++)
					y += frame[static_cast<size_t>(y0 + j) * o.stride + x0 + i];
			y /= k * k;
			int b = y, g = y, r = y;
			if (!o.gray) { // BT.601 full range, one chroma sample is enough here
				const uint8_t *c = uv + static_cast<size_t>(std::min(o.height - 1, cy) / 2) * o.stride +
						   (std::min(o.width - 1, cx) & ~1);
				const int cb = c[0] - 128, cr = c[1] - 128;
				r = y + ((359 * cr) >> 8);
				g = y - ((88 * cb + 183 * cr) >> 8);
				b = y + ((454 * cb) >> 8);
			}
			uint8_t *d = &out[(v * uw + u) * 3];
			d[0] = std::clamp(b, 0, 255);
			d[1] = std::clamp(g, 0, 255);
			d[2] = std::clamp(r, 0, 255);
			sum += y;
		}
	const float mean = static_cast<float>(sum) / (uw * uh);
	if (mean < 60) {
		const float gain = std::min(8.f, 90 / std::max(mean, 1.f));
		for (uint8_t &c : out)
			c = std::min(255.f, c * gain);
	}
	return out;
}

double now()
{
	static const auto start = std::chrono::steady_clock::now();
	return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

bool readAll(uint8_t *p, size_t n)
{
	while (n) {
		ssize_t r = read(0, p, n);
		if (r <= 0)
			return false;
		p += r;
		n -= r;
	}
	return true;
}

} // namespace

int facesMain(int argc, char **argv)
{
	Options o;
	if (!parse(argc, argv, o)) {
		fputs(kUsage, stderr);
		return 1;
	}
	ncnn::Net net;
	if (!loadNet(net, modelDir(o.models), "yunet", 1)) {
		fprintf(stderr, "sunfish-faces: cannot load the model\n");
		return 1;
	}
	const size_t bytes = static_cast<size_t>(o.stride) * o.height * (o.gray ? 2 : 3) / 2;
	std::vector<uint8_t> frame(bytes);

	// Shared memory: u64 sequence (odd while the writer copies), frame at byte 64.
	const uint8_t *shm = nullptr;
	if (o.shm) {
		int fd = open(o.shm, O_RDONLY | O_CLOEXEC);
		struct stat st;
		if (fd < 0 || fstat(fd, &st) || static_cast<size_t>(st.st_size) < 64 + bytes) {
			fprintf(stderr, "sunfish-faces: %s is missing or too small\n", o.shm);
			return 1;
		}
		void *m = mmap(nullptr, 64 + bytes, PROT_READ, MAP_SHARED, fd, 0);
		close(fd);
		if (m == MAP_FAILED)
			return 1;
		shm = static_cast<const uint8_t *>(m);
	}

	Tracker tracker(o.hold, o.smooth);
	const int order[4] = { 90, 0, 270, 180 };
	int turn = 0, probe = 0, processed = 0;
	uint64_t index = 0, lastSeq = 0;
	double due = 0;
	setvbuf(stdout, nullptr, _IOLBF, 0);
	while (!o.count || processed < o.count) {
		if (shm) {
			const auto *seq = reinterpret_cast<const std::atomic<uint64_t> *>(shm);
			const uint64_t before = seq->load(std::memory_order_acquire);
			if (before & 1 || before == lastSeq || now() < due) {
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
				continue;
			}
			memcpy(frame.data(), shm + 64, bytes);
			std::atomic_thread_fence(std::memory_order_acquire);
			if (seq->load(std::memory_order_relaxed) != before)
				continue;
			lastSeq = before;
			index = before / 2;
		} else {
			// Every frame is read, so the pipe never holds a stale one.
			if (!readAll(frame.data(), bytes))
				break;
			index++;
		}
		const double t = now();
		if (t < due)
			continue;
		due = o.hz > 0 ? std::max(due + 1 / o.hz, t) : 0;

		// Faces in sensor coordinates, looking for them turned by `rot`
		auto look = [&](int rot) {
			int uw, uh;
			const std::vector<uint8_t> bgr = upright(frame.data(), o, rot, uw, uh);
			std::vector<Face> det;
			for (const Face &f : yunet(net, bgr.data(), uw, uh, o.score)) {
				Face s = unrotate(f, rot, uw, uh, o.crop[2], o.crop[3]);
				s.x += o.crop[0];
				s.y += o.crop[1];
				for (int i = 0; i < 5; i++) {
					s.pts[2 * i] += o.crop[0];
					s.pts[2 * i + 1] += o.crop[1];
				}
				det.push_back(s);
			}
			return det;
		};
		auto total = [](const std::vector<Face> &d) {
			float sum = 0;
			for (const Face &f : d)
				sum += f.score;
			return sum;
		};
		int rot = o.rotate < 0 ? order[turn] : o.rotate;
		std::vector<Face> det = look(rot);
		// The detector also finds some faces sideways, so with nothing
		// found, and every fifth time anyway, try another orientation and
		// move there if it is clearly better.
		if (o.rotate < 0 && (det.empty() || processed % 5 == 4)) {
			probe = probe % 3 + 1;
			const int other = order[(turn + probe) % 4];
			std::vector<Face> d = look(other);
			if (total(d) > 1.15f * total(det)) {
				turn = (turn + probe) % 4;
				rot = other;
				det = std::move(d);
			}
		}

		const std::vector<Face> faces = tracker.update(det, t);
		printf("{\"frame\":%llu,\"t\":%.3f,\"rotate\":%d,\"ms\":%.1f,\"faces\":[",
		       static_cast<unsigned long long>(index), t, rot, (now() - t) * 1000);
		for (size_t i = 0; i < faces.size(); i++) {
			const Face &f = faces[i];
			printf("%s{\"id\":%d,\"box\":[%ld,%ld,%ld,%ld],\"score\":%.2f,\"held\":%s,\"landmarks\":[",
			       i ? "," : "", f.id, lround(f.x), lround(f.y), lround(f.w), lround(f.h),
			       f.score, f.held ? "true" : "false");
			for (int n = 0; n < 5; n++)
				printf("%s[%ld,%ld]", n ? "," : "", lround(f.pts[2 * n]), lround(f.pts[2 * n + 1]));
			printf("]}");
		}
		printf("]}\n");
		processed++;
	}
	return 0;
}
