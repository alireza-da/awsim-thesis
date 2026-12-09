# Ground-truth label for one over-the-air transmission (/v2x/ground_truth/labels).
#
# Published by the attack injector for EVERY transmission it forwards to
# /v2x/tx, genuine or not, so evaluation can join labels to transmissions on
# (sender_id, kind, msg_count, header.stamp). Never delivered to receivers:
# this is what a detector is scored against, not something it may see.

uint8 GENUINE = 0
# Status falsification, numbered as in VeReMi Extension (Kamel et al., 2020)
uint8 CONST_POS = 1
uint8 CONST_POS_OFFSET = 2
uint8 RANDOM_POS = 3
uint8 RANDOM_POS_OFFSET = 4
uint8 CONST_SPEED = 5
uint8 CONST_SPEED_OFFSET = 6
uint8 RANDOM_SPEED = 7
uint8 RANDOM_SPEED_OFFSET = 8
uint8 EVENTUAL_STOP = 9
uint8 DISRUPTIVE = 10
uint8 DATA_REPLAY = 11
uint8 DELAYED_MESSAGES = 12
uint8 GHOST_SYBIL = 16
# Intent attacks (this thesis)
uint8 INTENT_SHIFT = 101
uint8 INTENT_EQUIVOCATION = 102

std_msgs/Header header             # stamp = the transmission's own header.stamp
uint32 transmitter_station_id      # physical transmitter (ground truth)
uint32 sender_id                   # claimed sender id in the payload
uint8 kind                         # V2xTransmission.STATUS or INTENT
uint32 msg_count                   # payload msg_count
uint8 attack_type                  # GENUINE or one of the constants above
string attack                      # attack name, e.g. "const_pos_offset"
uint32[] targets                   # as in the transmission (empty = broadcast)
