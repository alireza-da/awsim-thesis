# Vehicle status broadcast: the core content of an SAE J2735 Basic Safety
# Message (BSM) / ETSI Cooperative Awareness Message (CAM).
#
# Every field is CLAIMED by the sender and may be false (Byzantine sender).
# The physical transmitter is known only to the channel emulator, via
# V2xTransmission, and is never delivered to receivers.

std_msgs/Header header          # stamp: generation time (sim clock); frame_id: map
uint32 sender_id                # claimed station id                      (BSM: id)
uint32 msg_count                # per-sender sequence number              (BSM: msgCnt)

geometry_msgs/Point position    # map frame, m                            (BSM: lat/long/elev)
float64 heading                 # rad in map frame, 0 = +x, CCW positive  (BSM: heading)
float64 speed                   # m/s, >= 0                               (BSM: speed)
float64 acceleration            # m/s^2, longitudinal                     (BSM: accelSet.long)
float64 yaw_rate                # rad/s, left turn positive (REP-103)     (BSM: accelSet.yaw)

float32 length                  # m                                       (BSM: size.length)
float32 width                   # m                                       (BSM: size.width)
