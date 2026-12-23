// mowbite_map_frame <data_dir>: ChangeFrameOfFiles. Prints one line; exit 0 done, 1 failed.
#include <iostream>

#include "mowbite_map/frame_files.h"
#include "mowbite_map/map_service.h"

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cout << "usage: mowbite_map_frame <data_dir>\n";
    return 1;
  }
  const auto step = mowbite_map::ChangeFrameOfFiles(argv[1], mowbite_map::MapService::Config().max_bytes);
  std::cout << step.text << "\n";
  return step.ok ? 0 : 1;
}
