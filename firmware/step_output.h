#pragma once

// Makes steps on the STEP and DIR pins with PIO, so that their timing does not
// depend on the processor. Steps wait in a queue until they are due.

#define STEP_OUTPUT_QUEUE_LENGTH 8

void step_output_init();

// Add a step to the queue, which must not be full. The interval is the time from
// this step to the next one, in seconds.
void step_output_push(int direction, float interval);

// Number of steps in the queue, which have not been made
unsigned int step_output_pending();

// Discard the queue. Returns the number of steps that were discarded. Every other
// step has been made when this returns.
unsigned int step_output_abort();
