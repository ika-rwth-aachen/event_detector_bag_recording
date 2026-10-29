// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <event_detector/EventDetector.hpp>
#include <event_detector_bag_recording_plugin/rules/record_bag/RecordBagRule.hpp>
#include <filesystem>
#include <pluginlib/class_list_macros.hpp>
#include <rosbag2_storage/qos.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <unordered_set>
#include <vector>

PLUGINLIB_EXPORT_CLASS(event_detector_bag_recording_plugin::RecordBagRule, event_detector::AnalysisRule)

namespace event_detector_bag_recording_plugin {

using namespace std::chrono_literals;

std::string RecordBagRule::getRuleName() const { return "event_detector_bag_recording_plugin::RecordBagRule"; }

void RecordBagRule::onInitialize() {
  loadRuleParameters();

  // Retrieve the "use_sim_time" parameter to adjust time handling for simulation contexts
  use_sim_time_ = ed_->get_parameter("use_sim_time", use_sim_time_);

  // Validate that the base directory for saving rosbags exists
  if (!std::filesystem::exists(std::filesystem::path(rosbag_base_path_))) {
    RCLCPP_ERROR(ed_->get_logger(), "Directory '%s' for recording does not exist. Shutting down.", rosbag_base_path_.c_str());
    rclcpp::shutdown();
    return;
  }

  start_recording_subscription_ = ed_->create_subscription<event_detector_bag_recording_msgs::msg::StartRecording>(
      start_recording_topic_, rclcpp::QoS{100}, std::bind(&RecordBagRule::startRecording, this, std::placeholders::_1));
  end_recording_subscription_ = ed_->create_subscription<event_detector_bag_recording_msgs::msg::EndRecording>(
      end_recording_topic_, rclcpp::QoS{100}, std::bind(&RecordBagRule::endRecording, this, std::placeholders::_1));
  end_recording_publisher_ =
      ed_->create_publisher<event_detector_bag_recording_msgs::msg::EndRecording>(end_recording_topic_, rclcpp::QoS{100});

  serialization_format_ = rmw_get_serialization_format();

  // Get analysis_period.default_period parameter from the parameter server and throw an error if not set
  if (!ed_->get_parameter("analysis.default_period", default_period_)) {
    RCLCPP_ERROR(ed_->get_logger(), "Parameter 'analysis.default_period' not set. Shutting down.");
    rclcpp::shutdown();
    return;
  }

  // Initialize last_time_ with zero time
  last_time_ = rclcpp::Time(0, 0, ed_->get_clock()->get_clock_type());
}

void RecordBagRule::loadRuleParameters() {
  this->loadRuleParameter<std::string>("rosbag_base_path", rosbag_base_path_, "/rosbags-saved");
  this->loadRuleParameter<std::string>("start_recording_topic", start_recording_topic_, "~/start_recording");
  this->loadRuleParameter<std::string>("end_recording_topic", end_recording_topic_, "~/end_recording");
  this->loadRuleParameter<std::string>("storage_id", storage_id_, "sqlite3");

  // storage_options.max_cache_size
  int64_t temp_max_cache_size = 0;
  this->loadRuleParameter<int64_t>("max_cache_size_in_bytes", temp_max_cache_size, 100000000);
  if (temp_max_cache_size < 0) {
    RCLCPP_ERROR(ed_->get_logger(), "Parameter 'max_cache_size_in_bytes' cannot be negative. Shutting down.");
    rclcpp::shutdown();
    return;
  }
  max_cache_size_ = static_cast<uint64_t>(temp_max_cache_size);

  // Check if the storage_id is valid
  std::unordered_set<std::string> valid_storage_ids = {"sqlite3", "mcap"};  // Adjust when more storage plugins become available
  if (valid_storage_ids.find(storage_id_) == valid_storage_ids.end()) {
    RCLCPP_ERROR(ed_->get_logger(), "Invalid storage_id '%s'. Shutting down.", storage_id_.c_str());
    rclcpp::shutdown();
    return;
  }

  // Load and validate `max_bagfile_size`
  int64_t temp_max_bagfile_size = 0;
  this->loadRuleParameter<int64_t>("max_bagfile_size", temp_max_bagfile_size, 0);
  if (temp_max_bagfile_size < 0) {
    RCLCPP_ERROR(ed_->get_logger(), "Parameter 'max_bagfile_size' cannot be negative. Shutting down.");
    rclcpp::shutdown();
    return;
  }
  max_bagfile_size_ = static_cast<uint64_t>(temp_max_bagfile_size);

  // Load and validate `max_bagfile_duration`
  int64_t temp_max_bagfile_duration = 0;
  this->loadRuleParameter<int64_t>("max_bagfile_duration", temp_max_bagfile_duration, 0);
  if (temp_max_bagfile_duration < 0) {
    RCLCPP_ERROR(ed_->get_logger(), "Parameter 'max_bagfile_duration' cannot be negative. Shutting down.");
    rclcpp::shutdown();
    return;
  }
  max_bagfile_duration_ = static_cast<uint64_t>(temp_max_bagfile_duration);
}

bool RecordBagRule::timeIsRunningBackwards() {
  return last_time_ > rclcpp::Time(0, 0, ed_->get_clock()->get_clock_type()) && last_time_ > ed_->now();
}

void RecordBagRule::evaluate() {
  rclcpp::Time now = ed_->now();  // Get the current time once for consistency

  if (handleTimeRunningBackwards(now)) {
    return;  // Exit if time is running backward.
  }

  last_time_ = now;  // Update last time for consistent tracking.

  if (id_to_bag_recording_.empty()) {
    RCLCPP_INFO(ed_->get_logger(), "Currently no recordings to process.");
    return;  // Exit if there are no recordings to process.
  }

  processRecordings(now);
}

void RecordBagRule::processRecordings(const rclcpp::Time& now) {
  RCLCPP_INFO(ed_->get_logger(), "Currently processing %lu recordings. Starting now ...", id_to_bag_recording_.size());

  for (auto& [id, bag_recording] : id_to_bag_recording_) {
    processSingleRecording(id, bag_recording, now);
  }
}

void RecordBagRule::processSingleRecording(const std::string& id, BagRecording& bag_recording, const rclcpp::Time& now) {
  rclcpp::Time latest_sample_stamp = bag_recording.current_read_position;

  // Process topics for the recording.
  for (const std::string& topic : bag_recording.topics) {
    processTopic(bag_recording, topic, latest_sample_stamp);
  }

  updateReadPosition(bag_recording, latest_sample_stamp);
  checkBufferedMessageAge(now, bag_recording);

  if (shouldStopRecording(now, bag_recording)) {
    publishEndRecordingRequest(id);
  }
}

void RecordBagRule::updateReadPosition(BagRecording& bag_recording, const rclcpp::Time& latest_sample_stamp) {
  if (latest_sample_stamp > bag_recording.current_read_position) {
    bag_recording.current_read_position = latest_sample_stamp + rclcpp::Duration::from_nanoseconds(1);
    RCLCPP_INFO(ed_->get_logger(), "Updated current_read_position to %.9f", bag_recording.current_read_position.seconds());
  } else {
    bag_recording.current_read_position = latest_sample_stamp;
    RCLCPP_INFO(ed_->get_logger(), "No samples retrieved from buffer, keeping current_read_position at %.9f",
                bag_recording.current_read_position.seconds());
  }
}

void RecordBagRule::checkBufferedMessageAge(const rclcpp::Time& now, const BagRecording& bag_recording) {
  if (now > bag_recording.recording_end_time + rclcpp::Duration::from_seconds(1.0)) {
    RCLCPP_WARN(ed_->get_logger(), "Most recent buffered message of at least one topic is %f seconds old",
                (now - bag_recording.recording_end_time).seconds());
  }
}

bool RecordBagRule::shouldStopRecording(const rclcpp::Time& now, const BagRecording& bag_recording) {
  return bag_recording.current_read_position >= bag_recording.recording_end_time ||                 // End time reached
         now > bag_recording.recording_end_time + rclcpp::Duration::from_seconds(default_period_);  // Default period exceeded
}

bool RecordBagRule::handleTimeRunningBackwards(const rclcpp::Time& now) {
  if (timeIsRunningBackwards()) {
    RCLCPP_WARN(ed_->get_logger(), "Time is running backwards. Stopping all recordings.");
    for (const auto& [id, _] : id_to_bag_recording_) {
      publishEndRecordingRequest(id);
    }
    last_time_ = now;  // Update last_time_ before exiting.
    return true;       // Indicate that time is running backward.
  }
  return false;  // Time is progressing normally.
}

void RecordBagRule::processTopic(BagRecording& bag_recording, const std::string& topic, rclcpp::Time& latest_sample_stamp) {
  int cnt = 0;
  rclcpp::Time t1 = rclcpp::Clock(RCL_SYSTEM_TIME).now();

  if (topic == "/tf_static") {
    // Handle static transforms if topic is /tf_static (transient local)
    cnt = handleTfStatic(bag_recording);
    bag_recording.topic_sample_counts[topic] += cnt;
  } else {
    // Process samples for other non-transient local datatypes
    try {
      cnt = processSamplesForTopic(bag_recording, topic, latest_sample_stamp);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(ed_->get_logger(), "Error writing data for topic '%s': %s", topic.c_str(), e.what());
    }
  }

  rclcpp::Time t2 = rclcpp::Clock(RCL_SYSTEM_TIME).now();
  if (cnt) {
    RCLCPP_INFO(ed_->get_logger(), "Recorded %d samples for topic '%s' in %f seconds.", cnt, topic.c_str(), (t2 - t1).seconds());
  }
}

int RecordBagRule::processSamplesForTopic(BagRecording& bag_recording,
                                          const std::string& topic,
                                          rclcpp::Time& latest_sample_stamp) {
  int cnt = 0;

#define DATATYPE(TYPE, VAR)                                                                                                \
  {                                                                                                                        \
    auto samples = buffer_->VAR.get(bag_recording.current_read_position, bag_recording.recording_end_time, "", "", topic); \
    if (!samples.empty()) {                                                                                                \
      for (const auto& sample : samples) {                                                                                 \
        bag_recording.writer->write(*(sample.msg), topic, sample.stamp);                                                   \
        if (use_sim_time_ && sample.stamp > bag_recording.latest_clock_time) {                                             \
          auto clock_msg = std::make_shared<rosgraph_msgs::msg::Clock>();                                                  \
          clock_msg->clock = sample.stamp;                                                                                 \
          bag_recording.writer->write(*clock_msg, "/clock", sample.stamp);                                                 \
          bag_recording.latest_clock_time = sample.stamp;                                                                  \
        }                                                                                                                  \
        if (sample.stamp > latest_sample_stamp) {                                                                          \
          latest_sample_stamp = sample.stamp;                                                                              \
        }                                                                                                                  \
        ++cnt;                                                                                                             \
      }                                                                                                                    \
      bag_recording.topic_sample_counts[topic] += cnt;                                                                     \
    }                                                                                                                      \
  }
#include <event_detector/datatypes.macro>
#undef DATATYPE

  return cnt;
}

int RecordBagRule::handleTfStatic(BagRecording& bag_recording) {
  int count = 0;
  // Retrieve static transform samples
  auto static_transform_samples = buffer_->tf2_msgs__TFMessage.get("", "", "/tf_static");

  if (static_transform_samples.empty()) {
    RCLCPP_INFO(ed_->get_logger(), "No static transforms to record.");
    return 0;
  }

  // latest_message_stamp should only be set if a new sample is written
  std::optional<rclcpp::Time> latest_message_stamp = std::nullopt;

  for (const auto& sample : static_transform_samples) {
    // Check if latest_tf_static_time is unset or if the current sample has a newer timestamp
    if (!bag_recording.latest_tf_static_time || sample.stamp > bag_recording.latest_tf_static_time.value()) {
      bag_recording.writer->write(*(sample.msg), "/tf_static", bag_recording.recording_start_time);

      // Update the current_latest_stamp to the current sample's timestamp
      latest_message_stamp = sample.stamp;
      ++count;
    }
  }
  // Update the latest_tf_static_time if a new sample was written
  // Set this after the loop to include all static transforms when writing /tf_static for the first time
  if (latest_message_stamp) {
    bag_recording.latest_tf_static_time = latest_message_stamp.value();
  }
  return count;
}

void RecordBagRule::publishEndRecordingRequest(const std::string& recording_id) {
  auto request = std::make_shared<event_detector_bag_recording_msgs::msg::EndRecording>();
  request->recording_id = recording_id;
  end_recording_publisher_->publish(*request);
}

void RecordBagRule::startRecording(event_detector_bag_recording_msgs::msg::StartRecording::ConstSharedPtr request) {
  std::string id = request->recording_id;
  if (isDuplicateRecordingRequest(id)) {
    return;
  }

  // Set up the storage options
  rosbag2_storage::StorageOptions storage_options = setupStorageOptions(id, request);

  // Check if bag file already exists, skip recording if it does, create a new recording otherwise
  if (bagFileExists(storage_options.uri)) {
    RCLCPP_WARN(ed_->get_logger(), "Bag file '%s' already exists. Skipping recording.", storage_options.uri.c_str());
    return;  // Skip this recording
  } else {
    // Insert the new recording into the map if the bag file does not exist yet
    initializeBagRecording(id, request);
  }

  std::vector<std::string> requested_topics = request->topics;

  rclcpp::Time start_time = request->start_time;
  rclcpp::Time end_time = request->end_time;

  // Calculate times for logging before setting the request fields
  double start_time_sec = start_time.seconds() + start_time.nanoseconds() * 1e-9;
  double end_time_sec = end_time.seconds() + end_time.nanoseconds() * 1e-9;
  double duration_sec = end_time_sec - start_time_sec;

  // Log the start time and duration
  RCLCPP_INFO(ed_->get_logger(),
              "Received request for a recording with ID %s starting from %.9f for duration %.6f seconds until %.9f",
              request->recording_id.c_str(), start_time_sec, duration_sec, end_time_sec);

  openWriter(id, storage_options);

  includeClockTopicIfNeeded(requested_topics, id);

  setupTopicMetadata(requested_topics, id);

  RCLCPP_INFO(ed_->get_logger(), "[RecordBagRule] Recording with id %s started.", id.c_str());
}

bool RecordBagRule::isDuplicateRecordingRequest(const std::string& id) {
  // Avoid processing duplicate recording requests by checking the existing recordings map.
  if (id_to_bag_recording_.count(id)) {
    RCLCPP_INFO(ed_->get_logger(), "[RecordBagRule] Duplicate recording request for id %s will be ignored.", id.c_str());
    return true;
  }
  return false;
}

rosbag2_storage::StorageOptions RecordBagRule::setupStorageOptions(
    const std::string& id, const event_detector_bag_recording_msgs::msg::StartRecording::ConstSharedPtr& request) {
  rosbag2_storage::StorageOptions storage_options;
  storage_options.storage_id = storage_id_;
  storage_options.uri = (rcpputils::fs::path(rosbag_base_path_) /
                         (id + "-" + request->rule + "-" + std::to_string(request->scenario_participants.size())))
                            .string();  // Inject metadata into filename
  return storage_options;
}

bool RecordBagRule::bagFileExists(const std::string& uri) { return std::filesystem::exists(uri); }

void RecordBagRule::initializeBagRecording(
    const std::string& id, const event_detector_bag_recording_msgs::msg::StartRecording::ConstSharedPtr& request) {
  id_to_bag_recording_[id] = std::move(BagRecording{
      rclcpp::Time(request->start_time.sec, request->start_time.nanosec,
                   ed_->get_clock()->get_clock_type()),  // recording_start_time
      rclcpp::Time(request->end_time.sec, request->end_time.nanosec,
                   ed_->get_clock()->get_clock_type()),  // recording_end_time
      rclcpp::Time(request->start_time.sec, request->start_time.nanosec,
                   ed_->get_clock()->get_clock_type()),  // current_read_position
      std::make_unique<rosbag2_cpp::Writer>(),           // writer
      request->topics,                                   // topics
      {},                                                // topic_sample_counts
      rclcpp::Time(request->start_time.sec, request->start_time.nanosec,
                   ed_->get_clock()->get_clock_type()),  // latest_clock_time
      std::nullopt                                       // latest_tf_static_time
  });
}

void RecordBagRule::openWriter(const std::string& id, rosbag2_storage::StorageOptions& storage_options) {
  storage_options.max_cache_size = max_cache_size_;  // Might improve performance
  storage_options.max_bagfile_size = max_bagfile_size_;
  storage_options.max_bagfile_duration = max_bagfile_duration_;
  rosbag2_cpp::ConverterOptions converter_options{};

  id_to_bag_recording_[id].writer->open(storage_options, converter_options);
}

void RecordBagRule::includeClockTopicIfNeeded(std::vector<std::string>& requested_topics, const std::string& id) {
  bool use_sim_time;
  if (ed_->get_parameter("use_sim_time", use_sim_time)) {
    if (std::find(requested_topics.begin(), requested_topics.end(), "/clock") == requested_topics.end()) {
      requested_topics.push_back("/clock");

      // Set up /clock topic metadata
      rosbag2_storage::TopicMetadata topic_metadata_clock{};
      topic_metadata_clock.name = "/clock";
      topic_metadata_clock.type = "rosgraph_msgs/msg/Clock";

      auto clock_endpoints = ed_->get_publishers_info_by_topic("/clock");
      // Fallback to default QoS if no publishers found
      if (clock_endpoints.empty()) {
        RCLCPP_WARN(ed_->get_logger(), "No publishers found for /clock. Using default QoS profile.");
        const auto default_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
        topic_metadata_clock.offered_qos_profiles.push_back(rosbag2_storage::Rosbag2QoS(default_qos));
      } else {
        for (const auto& info : clock_endpoints) {
          topic_metadata_clock.offered_qos_profiles.push_back(rosbag2_storage::Rosbag2QoS(info.qos_profile()));
        }
      }
      topic_metadata_clock.serialization_format = serialization_format_;
      id_to_bag_recording_[id].writer->create_topic(topic_metadata_clock);
    }
  }
}

void RecordBagRule::setupTopicMetadata(const std::vector<std::string>& requested_topics, const std::string& id) {
  // Retrieve topic names and types from the event detector
  std::map<std::string, std::vector<std::string>> topic_to_types = ed_->get_topic_names_and_types();

  for (const std::string& topic : requested_topics) {
    // Skip topics that are not present in the system
    if (topic_to_types.count(topic) == 0) {
      RCLCPP_WARN(ed_->get_logger(), "Requested topic '%s' is not available in the system. Skipping.", topic.c_str());
      continue;
    }

    // Special handling for the /clock and /tf_static topics
    if (topic == "/clock") {
      // /clock is already handled in includeClockTopicIfNeeded
      continue;
    } else if (topic == "/tf_static") {
      setupTfStaticMetadata(id, topic);
    } else {
      setupGeneralTopicMetadata(id, topic, topic_to_types[topic]);
    }
  }
}

void RecordBagRule::setupTfStaticMetadata(const std::string& id, const std::string& topic) {
  // Create metadata for /tf_static topic
  rosbag2_storage::TopicMetadata topic_metadata_tf_static{};
  topic_metadata_tf_static.name = topic;
  topic_metadata_tf_static.type = "tf2_msgs/msg/TFMessage";

  // Use reliable, transient-local QoS for /tf_static
  const auto default_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  topic_metadata_tf_static.offered_qos_profiles.push_back(rosbag2_storage::Rosbag2QoS(default_qos));
  topic_metadata_tf_static.serialization_format = serialization_format_;

  // Add /tf_static topic to the writer
  id_to_bag_recording_[id].writer->create_topic(topic_metadata_tf_static);
  RCLCPP_INFO(ed_->get_logger(), "Added metadata for /tf_static topic.");
}

void RecordBagRule::setupGeneralTopicMetadata(const std::string& id,
                                              const std::string& topic,
                                              const std::vector<std::string>& types) {
  // Create metadata for a general topic
  rosbag2_storage::TopicMetadata topic_metadata{};
  topic_metadata.name = topic;
  topic_metadata.type = types.front();  // Use the first type available for the topic

  // Retrieve QoS profiles from publishers or use default
  auto endpoints = ed_->get_publishers_info_by_topic(topic);
  if (endpoints.empty()) {
    // No publishers found, use a best-effort QoS profile
    RCLCPP_WARN(ed_->get_logger(), "No publishers found for topic '%s'. Using default QoS profile.", topic.c_str());
    const auto default_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    topic_metadata.offered_qos_profiles.push_back(rosbag2_storage::Rosbag2QoS(default_qos));
  } else {
    // Use QoS profiles offered by publishers
    for (const auto& info : endpoints) {
      topic_metadata.offered_qos_profiles.push_back(rosbag2_storage::Rosbag2QoS(info.qos_profile()));
    }
  }

  topic_metadata.serialization_format = serialization_format_;

  // Add the topic to the writer
  id_to_bag_recording_[id].writer->create_topic(topic_metadata);
  RCLCPP_INFO(ed_->get_logger(), "Added metadata for topic '%s'.", topic.c_str());
}

void RecordBagRule::endRecording(event_detector_bag_recording_msgs::msg::EndRecording::ConstSharedPtr request) {
  const auto logger = ed_->get_logger();

  // Record the start time
  rclcpp::Time start_time = rclcpp::Clock(RCL_SYSTEM_TIME).now();

  // Find the recording
  auto it = id_to_bag_recording_.find(request->recording_id);
  if (it == id_to_bag_recording_.end()) {
    RCLCPP_WARN(logger, "[RecordBagRule] Recording with id '%s' not found. Cannot be stopped.", request->recording_id.c_str());
    return;
  }

  BagRecording& bag_recording = it->second;  // Reference to the recording object

  // Log topic sample counts
  logTopicSampleCounts(logger, request->recording_id, bag_recording);

  // Close the writer and remove the recording from the map
  bag_recording.writer->close();
  id_to_bag_recording_.erase(it);

  // Record the end time and log duration
  rclcpp::Time end_time = rclcpp::Clock(RCL_SYSTEM_TIME).now();
  RCLCPP_INFO(logger, "[RecordBagRule] Recording with id '%s' stopped. Operation took %.6f seconds.",
              request->recording_id.c_str(), (end_time - start_time).seconds());
}

void RecordBagRule::logTopicSampleCounts(const rclcpp::Logger& logger,
                                         const std::string& recording_id,
                                         const BagRecording& bag_recording) {
  std::ostringstream log_message;
  log_message << "[RecordBagRule] Stopping recording with id " << recording_id << ". Topics recorded:\n";

  uint64_t total_samples = 0;
  for (const auto& [topic, count] : bag_recording.topic_sample_counts) {
    log_message << "  - Topic: '" << topic << "', Samples: " << count << "\n";
    total_samples += count;
  }

  RCLCPP_INFO(logger, "%s", log_message.str().c_str());
  RCLCPP_INFO(logger, "[RecordBagRule] Total samples recorded: %lu", total_samples);
}

}  // namespace event_detector_bag_recording_plugin
