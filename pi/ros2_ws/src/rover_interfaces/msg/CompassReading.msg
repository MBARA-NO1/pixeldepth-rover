# Heading from the WitMotion magnetometer (rover_localization/witmotion_compass).
# Angles in degrees, clockwise from north (compass convention, NOT the ROS convention).
std_msgs/Header header   # stamp: Pi time of reception; frame_id: compass

float64 true_heading_deg       # rover forward: magnetic_heading_deg + declination_deg + mount_yaw_deg
float64 magnetic_heading_deg   # sensor X axis, tilt-compensated
float64 declination_deg        # parameter (east positive)
float64 mount_yaw_deg          # parameter: rover forward relative to the sensor X axis
float64 roll_deg
float64 pitch_deg
float64 field_norm             # calibrated |m| (raw counts)
float64 field_ratio            # field_norm / reference (1.0 = like at calibration)
float64 dip_deg                # inclination of the calibrated field, down positive
bool disturbed                 # field_ratio or dip_deg outside the tolerance: do not trust the heading
