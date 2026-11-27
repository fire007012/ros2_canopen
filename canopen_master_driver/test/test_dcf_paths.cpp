#include <gtest/gtest.h>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <lely/co/val.h>
#include "canopen_master_driver/dcf_paths.hpp"

namespace fs = std::filesystem;

TEST(ConciseDcfPaths, ResolvesBesideRelocatedMasterAndRejectsMissingFile)
{
  char pattern[] = "/tmp/canopen-dcf-path-XXXXXX";
  const auto * created = mkdtemp(pattern);
  ASSERT_NE(created, nullptr);
  const fs::path root(created);
  struct Cleanup { fs::path path; ~Cleanup() { fs::remove_all(path); } } cleanup{root};
  std::unique_ptr<co_dev_t, decltype(&co_dev_destroy)> device(co_dev_create(127), co_dev_destroy);
  ASSERT_NE(device, nullptr);
  auto * object = co_obj_create(0x1f22);
  ASSERT_NE(object, nullptr);
  ASSERT_EQ(co_dev_insert_obj(device.get(), object), 0);
  auto * sub = co_sub_create(1, CO_DEFTYPE_DOMAIN);
  ASSERT_NE(sub, nullptr);
  ASSERT_EQ(co_obj_insert_sub(object, sub), 0);
  co_sub_set_flags(sub, CO_OBJ_FLAGS_UPLOAD_FILE);

  for (const auto * folder : {"install_a", "install_b"})
  {
    const auto directory = root / folder;
    fs::create_directory(directory);
    const auto binary = directory / "axis.bin";
    std::ofstream(binary) << "test";
    ASSERT_EQ(co_sub_set_upload_file(sub, "./axis.bin"), 0);
    ros2_canopen::resolve_concise_dcf_paths(device.get(), directory / "master.dcf");
    EXPECT_EQ(fs::path(co_sub_get_upload_file(sub)), binary);
    // Match the communication snapshot/restore performed by Lely NMT Reset.
    void * snapshot = nullptr;
    ASSERT_EQ(co_dev_write_dcf(device.get(), 0x1000, 0x1fff, &snapshot), 0);
    ASSERT_EQ(co_sub_set_upload_file(sub, "./axis.bin"), 0);
    ASSERT_EQ(co_dev_read_dcf(device.get(), nullptr, nullptr, &snapshot), 0);
    co_val_fini(CO_DEFTYPE_DOMAIN, &snapshot);
    EXPECT_EQ(fs::path(co_sub_get_upload_file(sub)), binary);
    // Explicit absolute paths retain their meaning.
    ros2_canopen::resolve_concise_dcf_paths(device.get(), root / "other/master.dcf");
    EXPECT_EQ(fs::path(co_sub_get_upload_file(sub)), binary);
    fs::remove(binary);
    EXPECT_THROW(ros2_canopen::resolve_concise_dcf_paths(device.get(), directory / "master.dcf"),
      std::runtime_error);
  }
}
