#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <string>
#include <utility>

// Bounded matching of original CDR messages. Stream zero is the full factory
// merged cloud; stream one is the original fisheye camera mosaic.
// Wait for a future watermark before choosing a nearest neighbour. This prevents
// an early camera callback from selecting the previous exposure.
template<class T> class FrameGroups {
  struct Sample { T value; int64_t stamp; };
 public:
  using Group=std::array<T,2>;
  using Emit=std::function<void(Group&&,int64_t)>;
  using Drop=std::function<void(T&&,const std::string&)>;
  FrameGroups(int64_t interval,Emit emit,Drop drop,bool require_imu=false):
    interval_(interval),require_imu_(require_imu),emit_(emit),drop_(drop) {
    latest_.fill(std::numeric_limits<int64_t>::min());
  }
  // Only call after the original raw IMU message has been accepted for writing.
  // The timestamps here are evidence of stored samples, never interpolated data.
  void push_imu(int64_t stamp) {
    if(!imu_.empty()&&stamp<=imu_.back())return;
    imu_.push_back(stamp);
    while(imu_.size()>512)imu_.pop_front();
    pump(false);
  }
  void push(size_t stream,T value,int64_t stamp) {
    if(stamp<=latest_[stream]) {
      drop_(std::move(value),stamp==latest_[stream]?"duplicate":"backward");return;
    }
    latest_[stream]=stamp;queues_[stream].push_back({std::move(value),stamp});pump(false);
    // Bound unmatched memory even if one source stops completely.
    for(auto& queue:queues_)while(queue.size()>6) {
      drop_(std::move(queue.front().value),"unmatched");queue.pop_front();
    }
  }
  void finish() {
    pump(true);
    for(auto& queue:queues_)while(!queue.empty()) {
      drop_(std::move(queue.front().value),"boundary");queue.pop_front();
    }
  }
  uint64_t complete=0,selected=0,rate_filtered=0,incomplete=0,imu_unmatched=0,camera_lidar_unmatched=0;
 private:
  void discard_anchor(const std::string& reason="unmatched") {
    drop_(std::move(queues_[0].front().value),reason);queues_[0].pop_front();++incomplete;
  }
  void pump(bool final) {
    while(!queues_[0].empty()) {
      const int64_t stamp=queues_[0].front().stamp;
      std::array<size_t,2> indices{};bool wait=false,bad=false;
      int64_t minimum=stamp,maximum=stamp;
      for(size_t stream=1;stream<2;++stream) {
        const int64_t tolerance=stream==1?50000000:20000000;
        auto& queue=queues_[stream];
        while(!queue.empty()&&queue.front().stamp<stamp-tolerance) {
          drop_(std::move(queue.front().value),"unmatched");queue.pop_front();
        }
        if(queue.empty()) {
          if(final||latest_[stream]>stamp+tolerance)bad=true;else wait=true;
          continue;
        }
        if(!final&&latest_[stream]<stamp) {wait=true;continue;}
        size_t best=0;
        auto distance=[stamp](int64_t value){return value>=stamp?value-stamp:stamp-value;};
        for(size_t index=1;index<queue.size();++index)
          if(distance(queue[index].stamp)<distance(queue[best].stamp))best=index;
        indices[stream]=best;
        if(distance(queue[best].stamp)>tolerance)bad=true;
        if(stream!=1){minimum=std::min(minimum,queue[best].stamp);maximum=std::max(maximum,queue[best].stamp);}
      }
      if(bad||maximum-minimum>20000000){discard_anchor();continue;}
      if(wait)break;
      const int64_t camera=queues_[1][indices[1]].stamp;
      if(camera-minimum>50000000||maximum-camera>50000000) {
        ++camera_lidar_unmatched;discard_anchor("camera_lidar_alignment");continue;
      }
      if(require_imu_) {
        const auto after=std::lower_bound(imu_.begin(),imu_.end(),camera);
        if(after==imu_.end()&&!final)break;
        if(after==imu_.begin()||after==imu_.end()||
           camera-*(after-1)>20000000||*after-camera>20000000) {
          ++imu_unmatched;discard_anchor("imu_alignment");continue;
        }
      }
      ++complete;if(origin_==std::numeric_limits<int64_t>::min())origin_=stamp;
      const int64_t bucket=(stamp-origin_)/interval_;
      const bool keep=bucket>previous_bucket_;
      Group group;
      for(size_t stream=0;stream<2;++stream) {
        auto& queue=queues_[stream];
        for(size_t index=0;index<indices[stream];++index) {
          drop_(std::move(queue.front().value),"unmatched");queue.pop_front();
        }
        if(keep)group[stream]=std::move(queue.front().value);
        else drop_(std::move(queue.front().value),"rate_policy");
        queue.pop_front();
      }
      if(keep){previous_bucket_=bucket;++selected;emit_(std::move(group),stamp);}
      else ++rate_filtered;
    }
  }
  int64_t interval_,origin_=std::numeric_limits<int64_t>::min(),previous_bucket_=-1;
  bool require_imu_;
  std::deque<int64_t> imu_;
  std::array<std::deque<Sample>,2> queues_;std::array<int64_t,2> latest_;
  Emit emit_;Drop drop_;
};
