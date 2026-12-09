# hw/sound/play: plays a file of hw/sound/state.
string name
# 0 to 100, the level of this sound.
uint8 volume
# Ends what plays and drops what waits; else it plays after them.
bool preempt
