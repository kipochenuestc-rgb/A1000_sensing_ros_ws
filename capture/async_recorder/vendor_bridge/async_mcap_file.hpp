#pragma once
// One bounded output queue across all volumes. Closing a volume is ordered with
// its writes, but never drains the entire output pipeline in the compression thread.
#include <mcap/writer.hpp>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <mutex>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>

namespace hasco_recording {
inline std::atomic<uint64_t> disk_queued{0},disk_peak{0},disk_written{0};
inline std::mutex disk_error_mutex;
inline std::string disk_error;
inline void set_disk_error(const std::string& error){std::lock_guard<std::mutex> guard(disk_error_mutex);disk_error=error;}
inline std::string get_disk_error(){std::lock_guard<std::mutex> guard(disk_error_mutex);return disk_error;}

class OutputFile {
 public:
  explicit OutputFile(const std::string& path){
    fd_=::open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC|O_DIRECT,0644);
    if(fd_<0)throw std::runtime_error("Cannot create MCAP output: "+std::string(std::strerror(errno)));
  }
  ~OutputFile(){close_once();}
  int descriptor()const{return fd_.load();}
  int close_once(){const int fd=fd_.exchange(-1);return fd<0 ? 0 : ::close(fd);}
 private:
  std::atomic<int> fd_{-1};
};

class DiskOutput {
  struct Job {std::shared_ptr<OutputFile> file;std::vector<std::byte> data;bool close=false;};
 public:
  DiskOutput():worker_([this]{consume();}){}
  ~DiskOutput(){finish();}
  void enqueue(std::shared_ptr<OutputFile> file,std::vector<std::byte> data,bool close=false){
    std::unique_lock<std::mutex> lock(mutex_);
    if(data.size()>limit)throw std::runtime_error("MCAP output batch exceeds queue capacity");
    changed_.wait(lock,[&]{return failed_||done_||buffered_+data.size()<=limit;});
    if(failed_||done_)throw std::runtime_error("MCAP output unavailable: "+get_disk_error());
    buffered_+=data.size();disk_queued=buffered_;disk_peak=std::max(disk_peak.load(),buffered_);
    queue_.push_back({std::move(file),std::move(data),close});changed_.notify_all();
  }
  void idle(){
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock,[&]{return failed_||(queue_.empty()&&!active_);});
  }
  void finish(){
    {std::lock_guard<std::mutex> lock(mutex_);done_=true;}
    changed_.notify_all();if(worker_.joinable())worker_.join();
  }
 private:
  void consume(){
    void* allocation=nullptr;std::shared_ptr<OutputFile> current;
    try{
      if(::posix_memalign(&allocation,alignment,direct_block)!=0)
        throw std::runtime_error("Cannot allocate aligned MCAP output buffer");
      auto* aligned=static_cast<std::byte*>(allocation);size_t filled=0;
      auto flush=[&](const std::byte* data,size_t bytes,bool direct){
        size_t offset=0;
        while(offset<bytes){
          const ssize_t written=::write(current->descriptor(),data+offset,bytes-offset);
          if(written<0&&errno==EINTR)continue;
          if(written<=0||(direct&&written%alignment))
            throw std::runtime_error("MCAP output write failed: "+std::string(std::strerror(errno)));
          offset+=written;disk_written+=written;
        }
      };
      for(;;){
        Job job;
        {std::unique_lock<std::mutex> lock(mutex_);changed_.wait(lock,[&]{return done_||!queue_.empty();});
          if(queue_.empty())break;
          job=std::move(queue_.front());queue_.pop_front();active_=true;}
        if(!current)current=job.file;
        if(current!=job.file)throw std::runtime_error("MCAP volume close/write order violated");
        size_t offset=0;
        while(offset<job.data.size()){
          const size_t bytes=std::min(direct_block-filled,job.data.size()-offset);
          std::memcpy(aligned+filled,job.data.data()+offset,bytes);filled+=bytes;offset+=bytes;
          if(filled==direct_block){flush(aligned,filled,true);filled=0;}
        }
        if(job.close){
          const size_t direct_bytes=filled/alignment*alignment;
          if(direct_bytes)flush(aligned,direct_bytes,true);
          if(filled>direct_bytes){
            // Write only the final partial sector through buffered I/O. No
            // padding or synchronous ftruncate is needed at volume rollover.
            const int flags=::fcntl(current->descriptor(),F_GETFL);
            if(flags<0||::fcntl(current->descriptor(),F_SETFL,flags&~O_DIRECT)<0)
              throw std::runtime_error("Cannot finalize MCAP tail");
            flush(aligned+direct_bytes,filled-direct_bytes,false);
          }
          if(current->close_once()!=0)throw std::runtime_error("MCAP close failed");
          current.reset();filled=0;
        }
        {std::lock_guard<std::mutex> lock(mutex_);buffered_-=job.data.size();disk_queued=buffered_;active_=false;}
        changed_.notify_all();
      }
      if(current)throw std::runtime_error("MCAP output ended without a volume close marker");
    }catch(const std::exception& e){
      set_disk_error(e.what());
      if(current)current->close_once();
      std::lock_guard<std::mutex> lock(mutex_);
      // Shared close-once ownership handles both an enqueued close marker and
      // a producer whose end() races with this failure, without double-close.
      for(const auto& job:queue_)job.file->close_once();
      queue_.clear();buffered_=0;disk_queued=0;failed_=true;active_=false;
      changed_.notify_all();
    }
    std::free(allocation);
  }
  static constexpr size_t limit=512*1024*1024,alignment=4096,direct_block=8*1024*1024;
  std::mutex mutex_;std::condition_variable changed_;std::deque<Job> queue_;
  size_t buffered_=0;bool active_=false,done_=false,failed_=false;std::thread worker_;
};
inline DiskOutput& output(){static DiskOutput instance;return instance;}
inline void finish_disk_output(){output().finish();}
inline void wait_for_disk_idle(){output().idle();}

class AsyncMcapFile:public mcap::IWritable {
 public:
  explicit AsyncMcapFile(const std::string& path){
    if(!get_disk_error().empty())throw std::runtime_error(get_disk_error());
    file_=std::make_shared<OutputFile>(path);
    pending_.reserve(batch_size);
  }
  ~AsyncMcapFile()override{end();}
  uint64_t size()const override{return logical_size_;}
  void end()override{
    if(!file_)return;
    try{output().enqueue(file_,std::move(pending_),true);}
    catch(const std::exception& e){set_disk_error(e.what());file_->close_once();}
    file_.reset();
  }
 protected:
  void handleWrite(const std::byte* data,uint64_t bytes)override{
    const auto error=get_disk_error();if(!error.empty())throw std::runtime_error(error);
    pending_.insert(pending_.end(),data,data+bytes);logical_size_+=bytes;
    if(pending_.size()>=batch_size){output().enqueue(file_,std::move(pending_));pending_={};pending_.reserve(batch_size);}
  }
 private:
  static constexpr size_t batch_size=4*1024*1024;
  std::shared_ptr<OutputFile> file_;uint64_t logical_size_=0;std::vector<std::byte> pending_;
};
}  // namespace hasco_recording
