# Compass of the camera viewing direction (pose.compass, 4.2), together with the VIO yaw of the
# same frame, so that the heading offset (6.3 step 1) can be estimated from one message.
# Angles in degrees, clockwise positive (compass convention, NOT the ROS convention). NaN = null.
std_msgs/Header header   # frame_id: phone_map

PhoneStamp phone
float64 true_heading_deg       # NaN when the phone could not compute the declination
float64 magnetic_heading_deg
float64 declination_deg        # NaN = unknown: compute it on the Pi from the RTK position
float64 accuracy_deg
int8 status                    # Android SENSOR_STATUS_* (0-3); -1 = null
float64 pitch_deg

bool tracking                  # ARCore tracking at this frame
float64 vio_yaw_deg            # local.yaw_deg (clockwise from phone_map forward); NaN when not tracking
