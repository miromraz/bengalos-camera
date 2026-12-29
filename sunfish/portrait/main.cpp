// One binary, two names: a single copy of ncnn on the phone's small root.
#include <cstring>

int facesMain(int argc, char **argv);
int portraitMain(int argc, char **argv);

int main(int argc, char **argv)
{
	const char *name = argc ? strrchr(argv[0], '/') : nullptr;
	name = name ? name + 1 : argc ? argv[0] : "";
	return strstr(name, "faces") ? facesMain(argc, argv) : portraitMain(argc, argv);
}
