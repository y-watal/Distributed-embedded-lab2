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

/*
 * The Pi zone's Raft history: log_raft() lines go to the console like log_line()
 * and are also appended to the file opened by log_raft_open(), each with the
 * wall-clock time it was queued. The log thread writes the file, never the caller.
 */
int log_raft_open(const char *path); /* append; 0, or -1 (console only) */
void log_raft(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* Writes out what's queued. For shutdown; may block. */
void log_flush(void);

#endif /* LOG_H */
