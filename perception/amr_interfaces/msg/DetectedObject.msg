# Semantic Object Detector 출력: Position/Class/Confidence
std_msgs/Header            header
int32                      class_id
string                     class_name
float32                    confidence
vision_msgs/BoundingBox2D  bbox
geometry_msgs/Point        position
float32                    distance
uint8                      source        # 0=CAMERA_ONLY 1=LIDAR_REFINED 2=FUSED
