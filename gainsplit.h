#ifndef DUMP1090_GAINSPLIT_H
#define DUMP1090_GAINSPLIT_H

// Adaptive gain for the VGA of an RTL-SDR's tuner. The usual adaptive gain sets its LNA and mixer, and with those the
// total. This moves gain between them and the VGA, with the same total, to where signals are the most
// above the noise. See gainsplit.c

struct modesMessage;

void gainsplitMessage(const struct modesMessage *mm);
void gainsplitSamples(const uint16_t *buf, unsigned length);    // magnitudes, without decoded messages

// A block of about a second has ended. 'idle': the usual adaptive gain isn't looking for another gain. Returns true if
// a comparison is running, so that nothing else should change the gain; *moved is set when the split has changed
bool gainsplitBlock(bool idle, int min_step, int max_step, bool *moved);

#endif
