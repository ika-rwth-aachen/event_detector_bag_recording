// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <event_detector/AnalysisRule.hpp>
#include <event_detector_bag_recording_msgs/msg/end_recording.hpp>
#include <event_detector_bag_recording_msgs/msg/start_recording.hpp>
#include <map>
#include <optional>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace event_detector_bag_recording_plugin {

/**
 * @brief Rule to record data buffered to ROS bag
 *
 * This class implements an analysis rule that facilitates recording
 * buffered messages to a ROS bag file. It handles time synchronization,
 * topic metadata setup, and recording management.
 */
class RecordBagRule : public event_detector::AnalysisRule {
 public:
  /**
   * @brief Loads and validates the rule's parameters
   *
   * Reads the rule-specific parameters from the parameter server,
   * applies defaults and shuts the node down on invalid values.
   */
  void loadRuleParameters() override;

  /**
   * @brief Returns the fully qualified name of this rule
   */
  std::string getRuleName() const override;

  /**
   * @brief Initializes the rule
   *
   * Loads the rule parameters, verifies that the rosbag output directory exists,
   * and sets up the subscriptions and publisher used to start and end recordings.
   */
  void onInitialize() override;

 protected:
  /**
   * @brief Struct for organizing a recording's metadata
   *
   * Contains information required to manage and track a recording, including:
   * - Timestamps for start, end, and the current read position
   * - Topics being recorded
   * - Sample counts for each topic
   * - Metadata about the /clock and /tf_static topics
   */
  struct BagRecording {
    rclcpp::Time recording_start_time;                  ///< The start time of the recording
    rclcpp::Time recording_end_time;                    ///< The end time of the recording
    rclcpp::Time current_read_position;                 ///< Tracks the current position in the recording buffer
    std::unique_ptr<rosbag2_cpp::Writer> writer;        ///< Writer instance for writing to ROS bag files
    std::vector<std::string> topics;                    ///< List of topics to be recorded
    std::map<std::string, int> topic_sample_counts;     ///< Number of samples recorded per topic
    rclcpp::Time latest_clock_time;                     ///< Latest time for the /clock topic written to the bag
    std::optional<rclcpp::Time> latest_tf_static_time;  ///< Latest time for /tf_static topic written to the bag
  };

  /**
   * @brief Evaluates RecordBagRule the rule
   *
   * This function is called periodically to evaluate the RecordBagRule.
   */
  void evaluate() override;

  /**
   * @brief Starts a new recording session
   *
   * This function handles the initialization of a new recording session
   * based on the provided StartRecording message. It validates the request,
   * sets up necessary metadata, and begins writing to the bag file.
   *
   * @param request The StartRecording message containing the session configuration
   */
  void startRecording(event_detector_bag_recording_msgs::msg::StartRecording::ConstSharedPtr request);

  /**
   * @brief Ends an existing recording session
   *
   * This function handles the termination of an ongoing recording session
   * based on the provided EndRecording message. It finalizes the bag file,
   * logs summary information about the recorded topics, and cleans up
   * metadata associated with the recording.
   *
   * @param request The EndRecording message containing the session identifier
   */
  void endRecording(event_detector_bag_recording_msgs::msg::EndRecording::ConstSharedPtr request);

  /**
   * @brief Checks if the time is running backwards
   *
   * Returns true if the current time is earlier than the last evaluated time,
   * indicating potential time desynchronization or playback looping.
   */
  bool timeIsRunningBackwards();

  /**
   * @brief Publishes a request to end a recording
   *
   * Sends an EndRecording message for the specified recording ID.
   */
  void publishEndRecordingRequest(const std::string& recording_id);

  /**
   * @brief Handles processing of all active recordings
   *
   * Iterates through all active recordings and processes each one to update
   * metadata, handle topic data, and manage the recording lifecycle.
   */
  void processRecordings(const rclcpp::Time& now);

  /**
   * @brief Processes a single recording
   *
   * Handles the recording of messages for a specific recording, including
   * topic data processing and recording termination checks.
   */
  void processSingleRecording(const std::string& id, BagRecording& bag_recording, const rclcpp::Time& now);

  /**
   * @brief Updates the read position for a recording
   *
   * Advances the read position in the recording buffer after processing new data.
   */
  void updateReadPosition(BagRecording& bag_recording, const rclcpp::Time& latest_sample_stamp);

  /**
   * @brief Checks the age of buffered messages
   *
   * Issues warnings if messages buffered for the recording are older than a threshold.
   */
  void checkBufferedMessageAge(const rclcpp::Time& now, const BagRecording& bag_recording);

  /**
   * @brief Determines if the recording should be stopped
   *
   * Checks if the recording has exceeded its configured duration or reached
   * the specified end time.
   */
  bool shouldStopRecording(const rclcpp::Time& now, const BagRecording& bag_recording);

  /**
   * @brief Handles detection of time running backward and stops recordings if necessary
   *
   * Ensures the system remains consistent when time synchronization issues or
   * playback looping cause time to run backward.
   */
  bool handleTimeRunningBackwards(const rclcpp::Time& now);

  /**
   * @brief Checks if the recording request is a duplicate
   *
   * Prevents processing of duplicate recording requests for the same ID.
   */
  bool isDuplicateRecordingRequest(const std::string& id);

  /**
   * @brief Sets up storage options for the recording
   *
   * Configures the ROS bag storage options, including file paths and metadata.
   */
  rosbag2_storage::StorageOptions setupStorageOptions(
      const std::string& id, const event_detector_bag_recording_msgs::msg::StartRecording::ConstSharedPtr& request);

  /**
   * @brief Checks if the bag file already exists
   *
   * Returns true if a file with the specified URI is already present in the filesystem.
   */
  bool bagFileExists(const std::string& uri);

  /**
   * @brief Initializes the BagRecording struct for a new recording
   *
   * Allocates and configures a new BagRecording instance, setting up initial
   * metadata and state for the recording.
   */
  void initializeBagRecording(const std::string& id,
                              const event_detector_bag_recording_msgs::msg::StartRecording::ConstSharedPtr& request);

  /**
   * @brief Opens the writer for recording
   *
   * Prepares the ROS bag writer for writing messages to the bag file.
   */
  void openWriter(const std::string& id, rosbag2_storage::StorageOptions& storage_options);

  /**
   * @brief Includes the /clock topic in the recording if needed
   *
   * Adds metadata for the /clock topic if the simulation time flag is enabled.
   */
  void includeClockTopicIfNeeded(std::vector<std::string>& requested_topics, const std::string& id);

  /**
   * @brief Sets up topic metadata for the requested topics
   *
   * Prepares the metadata required to record messages for the requested topics.
   */
  void setupTopicMetadata(const std::vector<std::string>& requested_topics, const std::string& id);

  /**
   * @brief Sets up metadata for the /tf_static topic
   *
   * Configures the QoS and serialization settings for the /tf_static topic.
   */
  void setupTfStaticMetadata(const std::string& id, const std::string& topic);

  /**
   * @brief Sets up metadata for general topics
   *
   * Configures topic metadata for topics other than /clock and /tf_static.
   */
  void setupGeneralTopicMetadata(const std::string& id, const std::string& topic, const std::vector<std::string>& types);

  /**
   * @brief Logs sample counts for each topic in the bag
   *
   * Provides detailed logging of the number of samples recorded per topic.
   */
  void logTopicSampleCounts(const rclcpp::Logger& logger, const std::string& recording_id, const BagRecording& bag_recording);

  /**
   * @brief Handles the recording of topics
   *
   * Writes topic messages to the bag file for the current recording.
   */
  void processTopic(BagRecording& bag_recording, const std::string& topic, rclcpp::Time& latest_sample_stamp);

  /**
   * @brief Records samples for a specific topic
   *
   * Retrieves and writes messages for a specific topic from the buffer to the bag file.
   */
  int processSamplesForTopic(BagRecording& bag_recording, const std::string& topic, rclcpp::Time& latest_sample_stamp);

  /**
   * @brief Handles the recording of /tf_static topic
   *
   * Writes static transform messages to the bag file.
   */
  int handleTfStatic(BagRecording& bag_recording);

 protected:
  /**
   * @brief Recording metadata storage
   */
  std::unordered_map<std::string, BagRecording> id_to_bag_recording_;

  /**
   * @brief ROS Subscription for starting recording to rosbag
   */
  rclcpp::Subscription<event_detector_bag_recording_msgs::msg::StartRecording>::SharedPtr start_recording_subscription_;

  /**
   * @brief ROS Subscription for ending recording to rosbag
   */
  rclcpp::Subscription<event_detector_bag_recording_msgs::msg::EndRecording>::SharedPtr end_recording_subscription_;

  /**
   * @brief ROS Publisher for ending recording
   */
  rclcpp::Publisher<event_detector_bag_recording_msgs::msg::EndRecording>::SharedPtr end_recording_publisher_;

  /**
   * @brief Serialization format
   */
  std::string serialization_format_;

  /**
   * @brief Filepath for storing recorded rosbags
   */
  std::string rosbag_base_path_;

  /**
   * @brief Topic for starting recordings
   */
  std::string start_recording_topic_{"~/start_recording"};

  /**
   * @brief Topic for ending recordings
   */
  std::string end_recording_topic_{"~/end_recording"};

  /**
   * @brief Default period for running analysis
   */
  double default_period_;

  /**
   * @brief Last time the rule was evaluated
   */
  rclcpp::Time last_time_;

  /**
   * @brief Flag to indicate if simulation time is enabled
   */
  bool use_sim_time_;

  /**
   * @brief Storage ID for rosbag storage (e.g., "sqlite3", "mcap")
   */
  std::string storage_id_;

  /**
   * @brief Maximum bagfile size in bytes
   */
  uint64_t max_bagfile_size_;

  /**
   * @brief Maximum bagfile duration in seconds
   */
  uint64_t max_bagfile_duration_;

  /**
   * @brief Maximum cache size in bytes
   */
  uint64_t max_cache_size_;
};

}  // namespace event_detector_bag_recording_plugin
