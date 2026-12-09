/*
 * Event lines from time-critical threads (timer, CAN receive, Raft). log_line()
 * copies the text into memory and returns; a background thread writes it out.
 * printf would block whenever the terminal can't keep up (an SSH link, a paused
 * scroll), and while it blocked the cockpit sent no heartbeats and Raft no
 * leader messages: 60 ms of that and the Nucleos elect a new leader.
 */
#ifndef LOG_H
#define LOG_H

void log_start(void);

/* One line, without the newline. Dropped (and counted) if the queue is full. */
void log_line(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* Writes out what's queued. For shutdown; may block. */
void log_flush(void);

#endif /* LOG_H */
