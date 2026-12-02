#pragma once
#include <rosbag2_storage/storage_factory.hpp>
#include <rosbag2_storage/storage_factory_interface.hpp>

std::shared_ptr<rosbag2_storage::storage_interfaces::ReadWriteInterface>
open_async_mcap(const rosbag2_storage::StorageOptions& options);

class AsyncMcapStorageFactory:public rosbag2_storage::StorageFactoryInterface {
 public:
  std::shared_ptr<rosbag2_storage::storage_interfaces::ReadOnlyInterface>
  open_read_only(const rosbag2_storage::StorageOptions& options)override{return fallback_.open_read_only(options);}
  std::shared_ptr<rosbag2_storage::storage_interfaces::ReadWriteInterface>
  open_read_write(const rosbag2_storage::StorageOptions& options)override{return open_async_mcap(options);}
 private:
  rosbag2_storage::StorageFactory fallback_;
};
