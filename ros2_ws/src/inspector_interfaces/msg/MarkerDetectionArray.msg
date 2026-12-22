# Every marker found in one camera frame
# header.stamp is the image time, so nodes can look up where the robot was when it was taken
std_msgs/Header header
MarkerDetection[] detections

# How long each stage took for this frame (ms): finding markers, pose estimation, and the whole callback
float32 detect_time_ms
float32 pose_time_ms
float32 processing_time_ms
