#
# meta data messages for camera images
#
std_msgs/Header header

# time stamp produced by camera, interpretation depends on camera model
uint64 camera_time

# computed brightness, either 0...255 (valid) or -1 (invalid)
int16 brightness

# exposure time in microseconds
uint32 exposure_time

# max allowed exposure time in microseconds
uint32 max_exposure_time

# gain in db
float32 gain

# Capture identity and a bounded camera-to-host clock reference. Zero latch fields
# mean unavailable; consumers must not infer synchronization from host arrival time.
uint64 camera_frame_id
uint64 acquisition_id
uint64 camera_latch_ns
uint64 host_latch_before_ns
uint64 host_latch_after_ns

# Actual GenICam TriggerDelay readback in microseconds; NaN if unavailable.
float64 trigger_delay_us
