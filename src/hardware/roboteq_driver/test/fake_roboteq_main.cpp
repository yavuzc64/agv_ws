// Test helper: runs a FakeRoboteq and exposes its pty under the path given as argv[1], so the
// real roboteq_node can be exercised end to end without hardware. Not installed.
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <thread>

#include "fake_roboteq.hpp"

namespace
{
volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) {g_stop = 1;}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: fake_roboteq <symlink-path>\n");
    return 2;
  }
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  FakeRoboteq fake;
  unlink(argv[1]);
  if (symlink(fake.path().c_str(), argv[1]) != 0) {
    std::perror("symlink");
    return 1;
  }
  std::printf("fake Roboteq on %s -> %s\n", argv[1], fake.path().c_str());
  std::fflush(stdout);
  while (!g_stop) {std::this_thread::sleep_for(std::chrono::milliseconds(100));}
  unlink(argv[1]);
  const auto cmds = fake.received();
  std::printf("received %zu commands; last 12:\n", cmds.size());
  for (std::size_t i = cmds.size() > 12 ? cmds.size() - 12 : 0; i < cmds.size(); ++i) {
    std::printf("  %s\n", cmds[i].c_str());
  }
  return 0;
}
