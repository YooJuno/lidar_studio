#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#ifdef _WIN32
#include <windows.h>
#endif

// A small executable in place of Python verifies bootstrap and argument wiring
// without downloading interpreters or installing packages in the test machine.
int main(int argc,char ** argv) {
  bool private_runtime=false,packages=false;
  for(int i=1;i<argc;++i) {
    private_runtime|=std::string(argv[i])=="--runtime-python";
    packages|=std::string(argv[i])=="--install-packages";
  }
  if(!private_runtime || !packages) return 3;
  std::filesystem::path config;
#ifdef _WIN32
  wchar_t value[32768]{};
  if(!GetEnvironmentVariableW(L"XDG_CONFIG_HOME",value,32768)) return 4;
  config=std::filesystem::path(value)/"lidar_viewer";
#else
  const char * value=std::getenv("XDG_CONFIG_HOME");if(!value) return 4;
  config=std::filesystem::u8path(value)/"lidar_viewer";
#endif
  std::filesystem::create_directories(config);
  std::ofstream file(config/"detector.cfg");file<<"private validated configuration";return file ? 0 : 5;
}
