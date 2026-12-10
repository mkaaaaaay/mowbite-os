# hw/sound/state, latched: the sound of a board that plays files from its own storage (sound = files in
# hw/capabilities).
# The board takes files and plays them now.
bool available
# files is what the board holds; false until it was read.
bool listed
# The complete files by name.
string[] files
# Bytes of the storage, 0 while unknown or where the board does not tell.
uint32 free_bytes
uint32 total_bytes
# The file of hw/sound/put on its way, empty without one, and how far it is.
string transfer
uint32 transfer_done
uint32 transfer_bytes
# How the last put or remove ended: the name, and empty for success or MOVING (the mower drove off or the blade came
# on: put it again), NO_SPACE or FAILED.
string last_name
string last_code
# What the board took of hw/sound/firmware_sounds in this run of the driver: quiet (definitions that keep the firmware
# from playing sounds of its own), own (its sounds are back, or it refused to keep quiet), empty before either.
string firmware_sounds
