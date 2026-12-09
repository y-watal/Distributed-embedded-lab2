#include "log.h"

#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <time.h>

#define LOG_LINES     512
#define LOG_LINE_SIZE 200

struct entry {
	char text[LOG_LINE_SIZE];
	bool raft;            /* also to the Raft log file */
	struct timespec when; /* wall clock, queued at */
};

static struct entry ring[LOG_LINES];
static unsigned head, count, dropped, raft_dropped;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t ready = PTHREAD_COND_INITIALIZER;
static FILE *raft_file; /* written by the log thread (or log_flush) only */

static void queue_line(bool raft, const char *fmt, va_list ap)
{
	struct timespec when;

	clock_gettime(CLOCK_REALTIME, &when);
	pthread_mutex_lock(&lock); /* held for a copy only, never for I/O */
	if (count == LOG_LINES) {
		dropped++;
		raft_dropped += raft;
	} else {
		struct entry *e = &ring[(head + count) % LOG_LINES];

		vsnprintf(e->text, LOG_LINE_SIZE, fmt, ap);
		e->raft = raft;
		e->when = when;
		count++;
		pthread_cond_signal(&ready);
	}
	pthread_mutex_unlock(&lock);
}

void log_line(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	queue_line(false, fmt, ap);
	va_end(ap);
}

void log_raft(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	queue_line(true, fmt, ap);
	va_end(ap);
}

int log_raft_open(const char *path)
{
	FILE *f = fopen(path, "a");

	if (!f) {
		perror(path);
		return -1;
	}
	setvbuf(f, NULL, _IOLBF, 0); /* each line reaches the file as written */
	pthread_mutex_lock(&lock);
	raft_file = f;
	pthread_mutex_unlock(&lock);
	return 0;
}

/* Takes one line (or the drop notice) out of the queue; lock held. */
static int take(struct entry *out, FILE **file)
{
	*file = raft_file;
	if (dropped) {
		snprintf(out->text, LOG_LINE_SIZE, "(%u event lines dropped: output too slow)",
			 dropped);
		out->raft = raft_dropped != 0;
		clock_gettime(CLOCK_REALTIME, &out->when);
		dropped = raft_dropped = 0;
		return 1;
	}
	if (!count) {
		return 0;
	}
	*out = ring[head];
	head = (head + 1) % LOG_LINES;
	count--;
	return 1;
}

static void write_line(const struct entry *e, FILE *file)
{
	/* stdout's own lock: the report thread holds it across its whole summary */
	flockfile(stdout);
	fputs(e->text, stdout);
	fputc('\n', stdout);
	funlockfile(stdout);

	if (e->raft && file) {
		struct tm tm;
		char stamp[32];

		localtime_r(&e->when.tv_sec, &tm);
		strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &tm);
		fprintf(file, "%s.%03ld %s\n", stamp, e->when.tv_nsec / 1000000L, e->text);
	}
}

static void *log_thread(void *arg)
{
	struct entry e;
	FILE *file;

	(void)arg;
	for (;;) {
		pthread_mutex_lock(&lock);
		while (!take(&e, &file)) {
			pthread_cond_wait(&ready, &lock);
		}
		pthread_mutex_unlock(&lock);
		write_line(&e, file);
	}
	return NULL;
}

void log_start(void)
{
	pthread_t t;

	if (pthread_create(&t, NULL, log_thread, NULL) == 0) {
		pthread_detach(t);
	}
}

void log_flush(void)
{
	struct entry e;
	FILE *file = NULL;

	for (;;) {
		pthread_mutex_lock(&lock);
		int got = take(&e, &file);

		pthread_mutex_unlock(&lock);
		if (!got) {
			break;
		}
		write_line(&e, file);
	}
	fflush(stdout);
	if (file) {
		fflush(file);
	}
}
