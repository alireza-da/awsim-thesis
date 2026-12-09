# One over-the-air transmission, as handed to the channel emulator on /v2x/tx.
#
# transmitter_station_id is GROUND TRUTH: the physical station that radiated
# this frame. The channel uses it, with simulator positions, to decide range
# and loss — so a sender that lies about its position or identity in the
# payload cannot fool the channel model. It is never forwarded: receivers on
# /v2x/rx/<name>/... get only the payload, exactly as a real radio would.

uint8 STATUS = 0
uint8 INTENT = 1

uint32 transmitter_station_id   # physical transmitter (ground truth)
uint8 kind                      # STATUS or INTENT
V2xStatus status                # meaningful when kind == STATUS
V2xIntent intent                # meaningful when kind == INTENT

uint32[] targets                # receiver station ids; empty = broadcast to everyone in range
