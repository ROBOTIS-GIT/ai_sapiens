# Motion token of a GR00T SONIC whole-body controller (for example Any2Any),
# published by sim2real every policy step (50 Hz) while a wbc_teleop state with
# a SONIC model runs. It is the token the decoder ran on in that step: the
# encoder's output (IDLE, POSE) or the external command (LATENT).
std_msgs/Header header
# Advances with every published step of this sim2real process.
uint32 sequence
# The sim2real state behavior that ran the step (for example teleop_any2any).
string state
# IDLE: the model's stand. POSE: the operator's reference. LATENT: an external token.
string mode
# Latent space of the token: <source_checkpoint_sha256 first 16 hex>@<checkpoint step>
# from the model's training_contract.json. A token is only meaningful to the
# checkpoint that produced it.
string checkpoint
float32[] token
