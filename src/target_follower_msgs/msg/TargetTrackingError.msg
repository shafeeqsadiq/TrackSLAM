# Custom ROS 2 message for visual target tracking telemetry
std_msgs/Header header

# Target detection status
bool target_detected

# Normalized pixel coordinate errors: [-1.0, 1.0] where (0.0, 0.0) is the camera center
float64 x_error
float64 y_error

# Target bounding box measurements in pixel space
float64 bbox_x
float64 bbox_y
float64 bbox_width
float64 bbox_height
float64 bbox_area

# Target bounding box area as a fraction of total image area: [0.0, 1.0]
float64 area_fraction

# Estimated distance and horizontal bearing angle
float64 estimated_distance   # in meters (based on bounding box size / depth)
float64 estimated_angle      # in radians relative to camera optical axis

# Image metadata
int32 image_width
int32 image_height
