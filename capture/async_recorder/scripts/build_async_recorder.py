#!/usr/bin/env python3
"""Build an isolated serialized ROS recorder; leave installed ROS unchanged."""
from pathlib import Path
import hashlib,json,platform,shutil,subprocess

ROOT=Path(__file__).resolve().parents[1]

def main():
    build=ROOT/'.runtime/async_recorder_build'
    build.mkdir(parents=True,exist_ok=True)
    def save(path,data):
        if not path.is_file() or path.read_text()!=data:path.write_text(data)
    upstream=ROOT/'recorder/upstream'
    manifest=json.loads((upstream/'manifest.json').read_text())
    for name,item in manifest['files'].items():
        if hashlib.sha256((upstream/name).read_bytes()).hexdigest()!=item['sha256']:
            raise SystemExit('MCAP upstream checksum mismatch: '+name)
    source=(upstream/'src/mcap_storage.cpp').read_text()
    def replace(before,after):
        nonlocal source
        if source.count(before)!=1:raise ValueError('Unexpected upstream MCAP source: '+before[:60])
        source=source.replace(before,after)
    replace('#include <mcap/mcap.hpp>','#include <mcap/mcap.hpp>\n#include "async_mcap_file.hpp"')
    replace('  std::unique_ptr<mcap::McapWriter> mcap_writer_;','  std::unique_ptr<hasco_recording::AsyncMcapFile> async_file_;\n  std::unique_ptr<mcap::McapWriter> mcap_writer_;')
    replace('''      auto status = mcap_writer_->open(relative_path_, options);
      if (!status.ok()) {
        throw std::runtime_error(status.message);
      }''','''      async_file_ = std::make_unique<hasco_recording::AsyncMcapFile>(relative_path_);
      mcap_writer_->open(*async_file_, options);''')
    replace('''  if (mcap_writer_) {
    mcap_writer_->close();
  }''','''  if (mcap_writer_) {
    try { mcap_writer_->close(); }
    catch (const std::exception& e) {
      hasco_recording::set_disk_error(e.what());
      mcap_writer_->terminate();
    }
  }
  if (async_file_) { async_file_->end(); }''')
    replace('''#include "pluginlib/class_list_macros.hpp"  // NOLINT
PLUGINLIB_EXPORT_CLASS(rosbag2_storage_plugins::MCAPStorage,
                       rosbag2_storage::storage_interfaces::ReadWriteInterface)''','''std::shared_ptr<rosbag2_storage::storage_interfaces::ReadWriteInterface>
open_async_mcap(const rosbag2_storage::StorageOptions& options) {
  auto storage = std::make_shared<rosbag2_storage_plugins::MCAPStorage>();
  storage->open(options);
  return storage;
}''')
    source=source.replace('rosbag2_storage_plugins','hasco_recording_storage_plugins')
    save(build/'async_mcap_storage.cpp',source)
    for directory in ('mcap_upstream','zstd_upstream'):
        source_root=ROOT/'recorder'/directory
        checked=json.loads((source_root/'manifest.json').read_text())
        for name,item in checked['files'].items():
            if hashlib.sha256((source_root/name).read_bytes()).hexdigest()!=item['sha256']:
                raise SystemExit('Compression upstream checksum mismatch: '+name)
    mcap_include=build/'mcap_include/mcap';mcap_include.mkdir(parents=True,exist_ok=True)
    for path in (ROOT/'recorder/mcap_upstream').iterdir():
        if path.suffix in ('.hpp','.inl') and path.name!='writer.inl':save(mcap_include/path.name,path.read_text())
    writer=mcap_include/'writer.inl';text=(ROOT/'recorder/mcap_upstream/writer.inl').read_text()
    before='  uncompressedBuffer_.reserve(chunkSize);\n}\n\nZStdWriter::~ZStdWriter()'
    if text.count(before)!=1:raise ValueError('Unexpected upstream Zstd constructor')
    text=text.replace(before,'''  const size_t workers = ZSTD_CCtx_setParameter(zstdContext_, ZSTD_c_nbWorkers, 6);
  if (ZSTD_isError(workers)) { throw std::runtime_error("Parallel Zstd is unavailable"); }
  ZSTD_CCtx_setParameter(zstdContext_, ZSTD_c_compressionLevel, 1);
  ZSTD_CCtx_setParameter(zstdContext_, ZSTD_c_jobSize, 1024 * 1024);
  uncompressedBuffer_.reserve(chunkSize);
}

ZStdWriter::~ZStdWriter()''')
    save(writer,text)
    save(build/'mcap.cpp','#include <stdexcept>\n#define MCAP_IMPLEMENTATION\n#include "mcap/mcap.hpp"\n')
    subprocess.run(['cmake','-S',str(ROOT/'recorder'),'-B',str(build),'-DCMAKE_BUILD_TYPE=Release'],check=True)
    # Force our adapters even when a deployment preserved old source mtimes.
    # Compression libraries are immutable and checksum-verified above.
    for obj in (build/'CMakeFiles/async_recorder.dir').rglob('*.o'):obj.unlink()
    subprocess.run(['cmake','--build',str(build),'--parallel','2'],check=True)
    target=ROOT/'recorder/bin/async_recorder';target.parent.mkdir(parents=True,exist_ok=True)
    temp=target.with_suffix('.tmp');shutil.copy2(build/'async_recorder',temp);temp.replace(target)
    report={'implementation':'native_grouped_pair_v1','architecture':platform.machine(),
            'binary_sha256':hashlib.sha256(target.read_bytes()).hexdigest(),
            'source_sha256':hashlib.sha256((ROOT/'vendor_bridge/async_recorder.cpp').read_bytes()).hexdigest(),
            'source_manifest':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [ROOT/'vendor_bridge/async_recorder.cpp',ROOT/'vendor_bridge/frame_groups.hpp',ROOT/'vendor_bridge/async_mcap_file.hpp',ROOT/'vendor_bridge/async_mcap_storage.hpp',ROOT/'recorder/CMakeLists.txt',Path(__file__).resolve()]},
            'mcap_upstream_tag':manifest['tag'],'mcap_upstream_manifest_sha256':hashlib.sha256((upstream/'manifest.json').read_bytes()).hexdigest(),
            'compression_workers':6,'zstd_level':1,'compression_library':'isolated_zstd_1.5.7',
            'compression_manifests':{name:hashlib.sha256((ROOT/'recorder'/name/'manifest.json').read_bytes()).hexdigest() for name in ('mcap_upstream','zstd_upstream')}}
    (target.parent/'build.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
