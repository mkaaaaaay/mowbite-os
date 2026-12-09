# hw/sound/tone: plays up to 8 notes in a row, for a warning without a file.
# Frequency of each note in Hz, 0 for a pause, and its length in ms.
uint16[] hz
uint16[] ms
# 0 to 100.
uint8 volume
bool preempt
