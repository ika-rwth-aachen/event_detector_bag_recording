# event_detector_bag_recording_plugin

Action plugin for the ROS 2 [event detector framework](https://github.com/ika-rwth-aachen/event_detector) that records buffered data to a ROS 2 bag ([rosbag2](https://github.com/ros2/rosbag2)) file on external trigger.

See the [repository README](../README.md) for an overview, quick start, and installation instructions.

## Launch Files

### [`event_detector_bag_recording_plugin.launch.py`](launch/event_detector_bag_recording_plugin.launch.py)

Wraps the core `event_detector.launch.py` and loads this plugin.

| Argument | Default | Description |
| --- | --- | --- |
| `name` | `event_detector_bag_recording_plugin` | node name |
| `namespace` | `""` | node namespace |
| `startup_state` | `None` | initial lifecycle state (1: unconfigured, 2: inactive, 3: active) |
| `params` | `event_detector_bag_recording_plugin/config/params.yml` | path to parameter file |
| `log_level` | `info` | ROS logging level (debug, info, warn, error, fatal) |

## Analysis Rules

### RecordBagRule

This rule records buffered data to a ROS 2 bag file. It starts and stops recordings on request, driven by `StartRecording` / `EndRecording` messages emitted by, e.g., another event detector running the [`event_detector_recording_trigger`](https://github.com/ika-rwth-aachen/event_detector_recording_trigger) plugin. Only topics previously buffered can be recorded.

#### Subscribed Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/start_recording` | [`event_detector_bag_recording_msgs/msg/StartRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/StartRecording.msg) | starts a recording: topics to record, start/end time, recording ID, triggering rule, scenario participants |
| `~/end_recording` | [`event_detector_bag_recording_msgs/msg/EndRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/EndRecording.msg) | stops the recording with the given recording ID as soon as possible |

Topic names are configurable via the `start_recording_topic` and `end_recording_topic` parameters.

##### Manually triggering a recording

The following command triggers the recording of the desired topics between a specified `start_time` and `end_time`:

```bash
ros2 topic pub -1 /event_detector_bag_recording_plugin/start_recording \
  event_detector_bag_recording_msgs/msg/StartRecording \
  "{
    recording_id: 'test_id',
    start_time: {sec: 1717608154, nanosec: 0},
    end_time: {sec: 1717608158, nanosec: 0},
    topics: ['/tf', '/tf_static', '/vehicles/Ego/object_list'],
    rule: 'test_rule_name',
    scenario_participants: ['Ego']
  }"
```

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/end_recording` | [`event_detector_bag_recording_msgs/msg/EndRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/EndRecording.msg) | end-recording request published when a recording reaches its configured `end_time` or duration |

#### Parameters

All parameters are relative to core event detector parameter [`rule_params.<RULE_NAME>.parameters`](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters). Core event detector topics and parameters are [documented here](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters).

| Parameter | Type | Default | Description | Options |
| --- | --- | --- | --- | --- |
| `rosbag_base_path` | `string` | `/` | directory recorded rosbags are written to |  |
| `start_recording_topic` | `string` | `~/start_recording` | topic to listen on for `StartRecording` messages |  |
| `end_recording_topic` | `string` | `~/end_recording` | topic for `EndRecording` messages (subscribed and published) |  |
| `storage_id` | `string` | `mcap` | rosbag2 storage plugin | `mcap`, `sqlite3` |
| `max_bagfile_size_in_bytes` | `int` | `0` | split the recording into multiple files at this size | `0` = no split |
| `max_bagfile_duration_in_seconds` | `int` | `0` | split the recording into multiple files at this duration | `0` = no split |
| `max_cache_size_in_bytes` | `int` | `100000000` | rosbag2 writer cache size |  |
