#include "options.h"

#include "cost_model.h"

Options opt;
bool SIMD = true;
CostModel cost_model = BOARD;

void parse_options(int argc, char** argv) {
  for (int i = 1; i < argc; i++) {
    const std::string name = argv[i];
    auto value = [&] { return i + 1 < argc ? argv[++i] : "0"; };
    if (name == "-q")          opt.qp = atoi(value());
    else if (name == "-o")     opt.output = value();
    else if (name == "-audio")   opt.audio = value();
    else if (name == "-n")     opt.max_frames = atoi(value());
    else if (name == "-j")     opt.threads = atoi(value());
    else if (name == "-mu")    opt.cycle_weight = atof(value());
    else if (name == "-tick")  opt.tick_cycles = atof(value()) * 1e6;
    else if (name == "-min")   opt.min_psnr = atof(value());
    else if (name == "-scalar") { SIMD = false; cost_model = SCALAR; }
    else if (name == "-simd")  {}  // now the default
    else if (name == "-lb")    sscanf(value(), "%f,%f", &opt.lambda_b, &opt.lambda_b_nonref);
    else if (name == "-b32")   opt.block32 = atoi(value());
    else if (name == "-g")     opt.gop = std::max(1, atoi(value()));
    else if (name == "-k")     opt.key_interval = std::max(1, atoi(value()));
    else if (name == "-l")     opt.lambda_scale = atof(value());
    else if (name == "-ofs")
      sscanf(value(), "%d,%d,%d,%d", &opt.qp_offset_i, &opt.qp_offset_b1, &opt.qp_offset_b2,
             &opt.qp_offset_b3);
    else opt.inputs.push_back(name);
  }
}
