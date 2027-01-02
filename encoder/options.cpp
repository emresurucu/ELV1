#include "options.h"

Options opt;

bool parse_options(int argc, char** argv) {
  for (int i = 1; i < argc; i++) {
    const std::string name = argv[i];
    auto value = [&] { return i + 1 < argc ? argv[++i] : "0"; };
    if (name == "-q")          opt.qp = atoi(value());
    else if (name == "-o")     opt.output = value();
    else if (name == "-audio") opt.audio = value();
    else if (name == "-n")     opt.max_frames = atoi(value());
    else if (name == "-j")     opt.threads = atoi(value());
    else if (name == "-min")   opt.min_psnr = atof(value());
    else if (name[0] == '-') {
      printf("unknown option %s\n", name.c_str());
      return false;
    }
    else opt.inputs.push_back(name);
  }
  return true;
}
