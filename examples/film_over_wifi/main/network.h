// Wi-Fi and the film's web server. The server must support range requests; most do, tools/serve.py too.
#pragma once
#include <stdint.h>

void network_start(void);  // returns when connected
int network_read(void* arg, uint32_t offset, void* buffer, int bytes);  // elv_read_t
