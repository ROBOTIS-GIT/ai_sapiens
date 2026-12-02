# Motion tokens for a sim2real latent state (kind wbc_teleop, input latent), for
# example from a VLA policy. sim2real feeds them to the SONIC decoder in place of
# its encoder.
#
# One message carries a chunk: tokens[k] is meant for k * dt seconds after
# sim2real receives the message (the sender skips what its own latency made
# stale). A newer message replaces the chunk. The last token holds until
# reference_timeout after its slot; then the robot returns to the model's stand.
std_msgs/Header header
# Advances with every message.
uint32 sequence
# Must equal the state's WbcLatent.checkpoint; other tokens are dropped.
string checkpoint
# Values per token (64 for GR00T SONIC).
uint32 token_dim
# Seconds between consecutive tokens (0.02: one per 50 Hz policy step).
float32 dt
# frames x token_dim, frame-major; 1 to 64 frames.
float32[] tokens
