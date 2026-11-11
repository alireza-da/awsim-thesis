# Intent broadcast: bounds on the sender's longitudinal motion over a future
# interval, as in Wang et al., "Conflict Analysis for Cooperative Maneuvering
# With Status and Intent Sharing via V2X Communication", IEEE T-IV 2023,
# Definition 2: v(t) in [speed_min, speed_max] and u(t) in [accel_min,
# accel_max] for t in [header.stamp, valid_until].
#
# No SAE J2735 or ETSI message carries these bounds; this is custom.
# Every field is CLAIMED by the sender and may be false.

std_msgs/Header header                  # stamp: generation time = start of interval; frame_id: map
uint32 sender_id                        # claimed station id
uint32 msg_count                        # per-sender sequence number

builtin_interfaces/Time valid_until     # end of the intent interval
float64 speed_min                       # m/s
float64 speed_max                       # m/s
float64 accel_min                       # m/s^2
float64 accel_max                       # m/s^2
