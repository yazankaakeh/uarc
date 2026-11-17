# header.stamp = stamp of the source image (enables end-to-end latency measurement)
std_msgs/Header header
string backend               # "color" | "yolo"
float32 processing_ms        # time spent inside the detector
Detection[] detections
