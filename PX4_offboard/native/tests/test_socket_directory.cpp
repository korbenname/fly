// Socket父目录校验回归：只操作本测试创建的临时目录，不启动控制器。
#include "jikl_fc01_system/socket_lease.hpp"

#include <cassert>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

namespace {

struct TemporaryDirectory {
  TemporaryDirectory() {
    char pattern[] = "/tmp/fc01_socket_directory_XXXXXX";
    const char* created = ::mkdtemp(pattern);
    if (!created)
      throw std::runtime_error("mkdtemp failed");
    path = created;
  }

  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }

  std::filesystem::path path;
};

mode_t permissions(const std::filesystem::path& path) {
  struct stat info {};
  assert(::lstat(path.c_str(), &info) == 0);
  return info.st_mode & 0777;
}

std::string rejection(const std::filesystem::path& parent, bool create_missing) {
  try {
    fc01::check_socket_parent((parent / "control.sock").string(), create_missing);
  } catch (const std::exception& error) {
    return error.what();
  }
  assert(false && "expected socket parent to be rejected");
  return {};
}

}  // namespace

int main() {
  TemporaryDirectory temporary;
  const auto original_umask = ::umask(0000);

  const auto missing = temporary.path / "missing" / "nested";
  const auto absent_error = rejection(missing, false);
  assert(absent_error.find("SOCKET_PARENT_LSTAT_FAILED") == 0);
  assert(absent_error.find("errno=2") != std::string::npos);
  assert(!std::filesystem::exists(missing));

  fc01::check_socket_parent((missing / "control.sock").string(), true);
  assert(permissions(missing) == 0700);
  assert(permissions(missing.parent_path()) == 0700);

  const auto existing = temporary.path / "existing";
  assert(std::filesystem::create_directory(existing));
  for (const mode_t mode : {mode_t(0700), mode_t(0750), mode_t(0755)}) {
    assert(::chmod(existing.c_str(), mode) == 0);
    fc01::check_socket_parent((existing / "control.sock").string(), true);
    assert(permissions(existing) == mode);
  }

  for (const mode_t mode : {mode_t(0775), mode_t(0757)}) {
    assert(::chmod(existing.c_str(), mode) == 0);
    const auto error = rejection(existing, true);
    assert(error.find("SOCKET_PARENT_WRITABLE_BY_GROUP_OR_OTHER") == 0);
    assert(error.find("expected_uid=") != std::string::npos);
    assert(error.find("actual_uid=") != std::string::npos);
    assert(error.find("mode=") != std::string::npos);
    assert(permissions(existing) == mode);
  }

  assert(::chmod(existing.c_str(), 0755) == 0);
  const auto symlink = temporary.path / "directory_link";
  assert(::symlink(existing.c_str(), symlink.c_str()) == 0);
  const auto symlink_error = rejection(symlink, true);
  assert(symlink_error.find("SOCKET_PARENT_SYMLINK") == 0);
  assert(std::filesystem::is_symlink(std::filesystem::symlink_status(symlink)));

  const auto regular_file = temporary.path / "ordinary_file";
  {
    std::ofstream file(regular_file);
    file << "fixture";
  }
  const auto file_error = rejection(regular_file, true);
  assert(file_error.find("SOCKET_PARENT_NOT_DIRECTORY") == 0);
  std::ifstream file(regular_file);
  std::string contents;
  file >> contents;
  assert(contents == "fixture");

  bool owner_case_checked = false;
  if (::geteuid() == 0) {
    const auto foreign = temporary.path / "foreign_owner";
    assert(std::filesystem::create_directory(foreign));
    assert(::chown(foreign.c_str(), 65534, 65534) == 0);
    const auto owner_error = rejection(foreign, true);
    assert(owner_error.find("SOCKET_PARENT_UID_MISMATCH") == 0);
    assert(owner_error.find("actual_uid=65534") != std::string::npos);
    owner_case_checked = true;
  }

  ::umask(original_umask);
  std::cout << "socket_parent_create_mode_and_validation: PASS\n";
  if (owner_case_checked)
    std::cout << "socket_parent_foreign_owner: PASS\n";
  else
    std::cout << "socket_parent_foreign_owner: SKIP (requires root fixture ownership)\n";
  return 0;
}
