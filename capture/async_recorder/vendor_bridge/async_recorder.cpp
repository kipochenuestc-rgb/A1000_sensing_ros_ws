// Preserve incoming CDR bytes; never compress, split or write in ROS callbacks.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_cpp/writers/sequential_writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include "async_mcap_storage.hpp"
#include "async_mcap_file.hpp"
#include "frame_groups.hpp"
#include <cstring>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>

using Json=nlohmann::json;
using Steady=std::chrono::steady_clock;
static volatile std::sig_atomic_t interrupted=0;
static void stop_handler(int){interrupted=1;}

static YAML::Node duration(const rmw_time_t& t){
  YAML::Node n;n["sec"]=t.sec;n["nsec"]=t.nsec;return n;
}
static YAML::Node qos_yaml(const rmw_qos_profile_t& q){
  YAML::Node n;n["history"]=int(q.history);n["depth"]=q.depth;
  n["reliability"]=int(q.reliability);n["durability"]=int(q.durability);
  n["deadline"]=duration(q.deadline);n["lifespan"]=duration(q.lifespan);
  n["liveliness"]=int(q.liveliness);n["liveliness_lease_duration"]=duration(q.liveliness_lease_duration);
  n["avoid_ros_namespace_conventions"]=q.avoid_ros_namespace_conventions;return n;
}

class Recorder:public rclcpp::Node {
  struct Item{std::shared_ptr<rclcpp::SerializedMessage> message;size_t topic,bytes;int64_t timestamp;};
  struct Counts{uint64_t received=0,written=0,accepted=0,filtered=0,unmatched=0,duplicates=0,dropped=0,dds_lost=0,bytes=0;int64_t first=0,last=0;};
 public:
  explicit Recorder(const Json& cfg):Node("hasco_async_recorder"),cfg_(cfg),limit_(cfg.at("queue_bytes")),
    writer_(std::make_unique<rosbag2_cpp::writers::SequentialWriter>(std::make_unique<AsyncMcapStorageFactory>())) {
    rosbag2_storage::StorageOptions options;
    options.uri=cfg.at("bag_uri");options.storage_id="mcap";
    options.max_bagfile_size=cfg.at("split_bytes");options.max_cache_size=0;
    options.storage_config_uri=cfg.at("storage_config_uri");
    writer_.open(options,{"cdr","cdr"});
    frame_groups_=std::make_unique<FrameGroups<Item>>(cfg.at("group_interval_ns"),
      [this](std::array<Item,2>&& group,int64_t){
        size_t bytes=0;for(const auto& item:group)bytes+=item.bytes;
        if(bytes>limit_-queued_){
          for(const auto& item:group)++counts_[item.topic].dropped;
          error_="Receive queue capacity exceeded; complete frame group rejected";failed_=true;return;
        }
        for(auto& item:group)enqueue(std::move(item));
      },[this](Item&& item,const std::string& reason){
        auto& count=counts_[item.topic];
        if(reason=="rate_policy")++count.filtered;
        else if(reason=="duplicate")++count.duplicates;
        else ++count.unmatched;
        if(reason=="backward"){error_="Source acquisition timestamp moved backwards";failed_=true;}
      },false); // This six-topic profile does not record raw IMU.
    const auto grouped=cfg.value("grouped_topics", std::vector<std::string>{"/point_cloud_hasco_4lidars","/Data_Cam_Global"});
    if(grouped.size()!=2 || grouped[0]==grouped[1])throw std::runtime_error("Expected two distinct grouped topics");
    for(const auto& name:grouped){
      const bool present=std::any_of(cfg.at("topics").begin(),cfg.at("topics").end(),[&](const Json& t){return t.at("name")==name;});
      if(!present)throw std::runtime_error("Grouped topic missing from recording: "+name);
    }
    auto until=Steady::now()+std::chrono::seconds(2);
    // Discovery runs in DDS independently of this executor.
    while(!interrupted&&Steady::now()<until)std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto discovered=get_topic_names_and_types();
    for(const auto& t:cfg.at("topics")){
      const size_t index=names_.size();const std::string name=t.at("name"),type=t.at("type");
      auto found=discovered.find(name);
      if(found!=discovered.end()&&(found->second.size()!=1||found->second.front()!=type))
        throw std::runtime_error("Unexpected ROS type for "+name);
      const auto& q=t.at("qos");auto qos=rclcpp::QoS(rclcpp::KeepLast(q.at("depth").get<size_t>()));
      if(q.at("reliability")=="reliable")qos.reliable();else qos.best_effort();
      if(q.at("durability")=="transient_local")qos.transient_local();else qos.durability_volatile();
      YAML::Node profiles(YAML::NodeType::Sequence);
      for(const auto& publisher:get_publishers_info_by_topic(name))profiles.push_back(qos_yaml(publisher.qos_profile().get_rmw_qos_profile()));
      if(!profiles.size())profiles.push_back(qos_yaml(qos.get_rmw_qos_profile()));
      YAML::Emitter offered;offered<<profiles;
      writer_.create_topic({name,type,"cdr",offered.c_str()});
      names_.push_back(name);types_.push_back(type);counts_.emplace_back();
      auto slot=std::find(grouped.begin(),grouped.end(),name);
      group_slots_.push_back(slot==grouped.end()?-1:int(slot-grouped.begin()));
      rclcpp::SubscriptionOptions sub_options;
      groups_.push_back(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
      sub_options.callback_group=groups_.back();
      sub_options.event_callbacks.message_lost_callback=[this,index](rclcpp::QOSMessageLostInfo& info){
        std::lock_guard<std::mutex> guard(mutex_);counts_[index].dds_lost+=info.total_count_change;
      };
      subscriptions_.push_back(create_generic_subscription(name,type,qos,
        [this,index](std::shared_ptr<rclcpp::SerializedMessage> m){receive(index,std::move(m));},sub_options));
    }
    worker_=std::thread([this]{consume();});
  }
  ~Recorder(){try{finish();}catch(const std::exception& e){std::cerr<<"Recorder close failed: "<<e.what()<<'\n';}}
  bool failed()const{return failed_.load()||!hasco_recording::get_disk_error().empty();}
  void report(const std::string& state){
    Json j={{"implementation","native_grouped_pair_v1"},{"state",state},{"error",""},
      {"disk_io_mode","aligned_direct_io"},
      {"queue_limit_bytes",limit_},{"elapsed_s",std::chrono::duration<double>(Steady::now()-begin_).count()}};
    j["disk_queue_bytes"]=hasco_recording::disk_queued.load();j["disk_peak_queue_bytes"]=hasco_recording::disk_peak.load();
    j["disk_written_bytes"]=hasco_recording::disk_written.load();j["disk_error"]=hasco_recording::get_disk_error();
    {
      std::lock_guard<std::mutex> guard(mutex_);
      if(state=="receiving"&&std::chrono::duration<double>(Steady::now()-begin_).count()>8.){
        const auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
        for(size_t index=0;index<names_.size();++index){
          if(cfg_.contains("watchdog_topics")){
            const auto& required=cfg_.at("watchdog_topics");
            if(std::find(required.begin(),required.end(),names_[index])==required.end())continue;
          }else if(names_[index]=="/tf_static"||names_[index].rfind("/gnss/",0)==0)continue;
          if(!counts_[index].last||now-counts_[index].last>3000000000LL){
            error_="Required source stopped publishing: "+names_[index];failed_=true;
          }
        }
      }
      j["queue_bytes"]=queued_;j["peak_queue_bytes"]=peak_;j["in_flight_bytes"]=in_flight_;
      j["maximum_write_s"]=maximum_write_;j["total_write_s"]=total_write_;j["error"]=error_;
      uint64_t received=0,written=0,accepted=0,filtered=0,unmatched=0,duplicates=0,dropped=0,dds=0;
      j["topics"]=Json::object();
      for(size_t i=0;i<names_.size();++i){const auto& c=counts_[i];
        j["topics"][names_[i]]={{"received",c.received},{"written",c.written},{"queue_dropped",c.dropped},
          {"accepted",c.accepted},{"rate_policy_excluded",c.filtered},{"unmatched_or_boundary",c.unmatched},{"duplicate_header_excluded",c.duplicates},
          {"dds_reported_lost",c.dds_lost},{"serialized_bytes",c.bytes},{"first_receive_ns",c.first},{"last_receive_ns",c.last}};
        received+=c.received;written+=c.written;accepted+=c.accepted;filtered+=c.filtered;
        unmatched+=c.unmatched;duplicates+=c.duplicates;dropped+=c.dropped;dds+=c.dds_lost;
      }
      j["received_messages"]=received;j["written_messages"]=written;j["queue_dropped_messages"]=dropped;
      j["dds_reported_lost_messages"]=dds;j["accepted_messages"]=accepted;
      j["rate_policy_excluded_messages"]=filtered;j["unmatched_or_boundary_messages"]=unmatched;
      j["duplicate_header_excluded_messages"]=duplicates;
      j["frame_groups"]={{"target_hz",1e9/cfg_.at("group_interval_ns").get<double>()},
        {"complete",frame_groups_->complete},{"selected",frame_groups_->selected},
        {"rate_policy_excluded",frame_groups_->rate_filtered},{"incomplete",frame_groups_->incomplete},
        {"imu_unmatched",frame_groups_->imu_unmatched},{"camera_lidar_unmatched",frame_groups_->camera_lidar_unmatched}};
      j["all_accepted_written"]=(state=="closed"&&accepted==written&&hasco_recording::get_disk_error().empty());
    }
    const std::string path=cfg_.at("stats_file");
    {std::ofstream file(path+".tmp");file<<j.dump(2)<<'\n';if(!file)throw std::runtime_error("Cannot write receiver statistics");}
    std::filesystem::rename(path+".tmp",path);
    std::ofstream timeline(path+".timeline.jsonl",std::ios::app);
    timeline<<Json{{"unix_s",std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count()},
      {"state",state},{"queue_bytes",j["queue_bytes"]},{"disk_queue_bytes",j["disk_queue_bytes"]},
      {"maximum_write_s",j["maximum_write_s"]},{"written_messages",j["written_messages"]},
      {"queue_dropped_messages",j["queue_dropped_messages"]},{"frame_groups",j["frame_groups"]}}.dump()<<'\n';
  }
  void finish(){
    {std::lock_guard<std::mutex> guard(mutex_);if(!finishing_)frame_groups_->finish();finishing_=true;}
    available_.notify_all();if(worker_.joinable())worker_.join();
    if(!closed_){writer_.close();hasco_recording::finish_disk_output();closed_=true;}
  }
 private:
  void enqueue(Item item){
    ++counts_[item.topic].accepted;queued_+=item.bytes;queue_.push_back(std::move(item));
    peak_=std::max(peak_,queued_);available_.notify_one();
  }
  void receive(size_t topic,std::shared_ptr<rclcpp::SerializedMessage> m){
    const size_t bytes=m->size();
    std::lock_guard<std::mutex> guard(mutex_);
    if(finishing_)return;
    auto& c=counts_[topic];++c.received;c.bytes+=bytes;
    const auto stamp=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    if(c.received==1)c.first=stamp;
    c.last=stamp;
    const bool raw_imu=names_[topic]==cfg_.value("raw_imu_topic",std::string("/Data_IMU"));
    int64_t acquisition=0;
    if(group_slots_[topic]>=0||raw_imu){
      const auto& data=m->get_rcl_serialized_message();int32_t seconds=0;uint32_t nanos=0;
      if(bytes<12||data.buffer[0]!=0||data.buffer[1]!=1){error_="Invalid acquisition header CDR";failed_=true;++c.unmatched;return;}
      std::memcpy(&seconds,data.buffer+4,4);std::memcpy(&nanos,data.buffer+8,4);
      if(seconds<946684800||nanos>=1000000000){error_="Invalid acquisition header clock basis";failed_=true;++c.unmatched;return;}
      acquisition=int64_t(seconds)*1000000000+nanos;
      if(!raw_imu){
        frame_groups_->push(group_slots_[topic],{std::move(m),topic,bytes,stamp},acquisition);
        return;
      }
    }
    if(bytes>limit_-queued_){++c.dropped;error_="Receive queue capacity exceeded; recording stopped explicitly";failed_=true;return;}
    enqueue({std::move(m),topic,bytes,stamp});
    if(raw_imu)frame_groups_->push_imu(acquisition);
  }
  void consume(){
    try{
      for(;;){
        Item item;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          available_.wait(lock,[this]{return finishing_||!queue_.empty();});
          if(queue_.empty())break;
          item=std::move(queue_.front());queue_.pop_front();queued_-=item.bytes;in_flight_=item.bytes;
        }
        const auto start=Steady::now();
        writer_.write(std::move(item.message),names_[item.topic],types_[item.topic],rclcpp::Time(item.timestamp,RCL_SYSTEM_TIME));
        const double seconds=std::chrono::duration<double>(Steady::now()-start).count();
        {std::lock_guard<std::mutex> guard(mutex_);++counts_[item.topic].written;in_flight_=0;
          maximum_write_=std::max(maximum_write_,seconds);total_write_+=seconds;}
      }
    }catch(const std::exception& e){
      std::lock_guard<std::mutex> guard(mutex_);error_=e.what();failed_=true;
    }
  }
  Json cfg_;const size_t limit_;rosbag2_cpp::Writer writer_;
  std::vector<std::string> names_,types_;std::vector<Counts> counts_;
  std::vector<int> group_slots_;std::unique_ptr<FrameGroups<Item>> frame_groups_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;
  std::vector<rclcpp::CallbackGroup::SharedPtr> groups_;
  std::deque<Item> queue_;std::mutex mutex_;std::condition_variable available_;std::thread worker_;
  size_t queued_=0,peak_=0,in_flight_=0;double maximum_write_=0,total_write_=0;
  bool finishing_=false,closed_=false;std::atomic<bool> failed_{false};std::string error_;
  Steady::time_point begin_=Steady::now();
};

int main(int argc,char** argv){
  if(argc!=2){std::cerr<<"Usage: async_recorder SESSION_CONFIG.json\n";return 2;}
  try{
    Json cfg;{std::ifstream input(argv[1]);input>>cfg;}
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT,stop_handler);std::signal(SIGTERM,stop_handler);
    auto recorder=std::make_shared<Recorder>(cfg);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),cfg.value("executor_threads",2));
    executor.add_node(recorder);std::thread reception([&executor]{executor.spin();});
    try{
      while(!interrupted&&!recorder->failed()&&rclcpp::ok()){
        recorder->report("receiving");std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
    }catch(...){executor.cancel();reception.join();throw;}
    executor.cancel();reception.join();recorder->report("draining");recorder->finish();recorder->report("closed");
    const bool failed=recorder->failed();recorder.reset();rclcpp::shutdown();return failed?1:0;
  }catch(const std::exception& e){std::cerr<<"Recorder failed: "<<e.what()<<'\n';return 1;}
}
