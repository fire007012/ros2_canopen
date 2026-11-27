#ifndef CANOPEN_MASTER_DRIVER_DCF_PATHS_HPP_
#define CANOPEN_MASTER_DRIVER_DCF_PATHS_HPP_

#include <filesystem>
#include <memory>
#include <stdexcept>
#include <lely/co/dcf.h>
#include <lely/co/dev.h>
#include <lely/co/obj.h>

namespace ros2_canopen
{
// Lely retains UploadFile verbatim and opens it later during slave boot.
// Resolve them before constructing the master, which snapshots communication
// parameters and restores that snapshot on every Reset.
inline void resolve_concise_dcf_paths(co_dev_t * device, const std::filesystem::path & master_dcf)
{
  const auto directory = std::filesystem::absolute(master_dcf).parent_path();
  for (unsigned node = 1; node <= 127; ++node)
  {
    auto * sub = co_dev_find_sub(device, 0x1f22, node);
    if (!sub) continue;
    const auto * filename = co_sub_get_upload_file(sub);
    if (!filename || !*filename) continue;
    auto path = std::filesystem::path(filename);
    if (path.is_relative()) path = directory / path;
    path = path.lexically_normal();
    if (!std::filesystem::is_regular_file(path))
      throw std::runtime_error("CANopen concise DCF file missing: " + path.string());
    if (co_sub_set_upload_file(sub, path.c_str()) != 0)
      throw std::runtime_error("Cannot resolve CANopen concise DCF file: " + path.string());
  }
}

inline __co_dev * load_master_dcf(const std::string & text, const std::string & binary)
{
  std::unique_ptr<co_dev_t, decltype(&co_dev_destroy)> device(
    co_dev_create_from_dcf_file(text.c_str()), co_dev_destroy);
  if (!device) throw std::runtime_error("Cannot load CANopen master DCF: " + text);
  if (!binary.empty() && co_dev_read_dcf_file(device.get(), nullptr, nullptr, binary.c_str()) != 0)
    throw std::runtime_error("Cannot load CANopen master binary DCF: " + binary);
  resolve_concise_dcf_paths(device.get(), text);
  return reinterpret_cast<__co_dev *>(device.release());
}
}  // namespace ros2_canopen
#endif
