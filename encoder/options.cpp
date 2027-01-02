#include "cost_model.h"
#include "options.h"

Options opt;
Board board;

static double memory_speed(const std::string& value) {
  return value == "octal" ? OCTAL_MEMORY : value == "quad" ? QUAD_MEMORY : atof(value.c_str());
}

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
    else if (name == "-mem")   opt.memory = memory_speed(value());
    else if (name == "-cpu")   opt.cpu = atof(value());
    else if (name[0] == '-') {
      printf("unknown option %s\n", name.c_str());
      return false;
    }
    else opt.inputs.push_back(name);
  }
  if (!(opt.memory >= 5) || !(opt.cpu >= 5 && opt.cpu <= 100)) {
    puts("-mem: octal, quad or MB/s (at least 5); -cpu: 5 to 100");
    return false;
  }
  board.set_memory(opt.memory);
  return true;
}
