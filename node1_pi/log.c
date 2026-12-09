#include "log.h"

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>

#define LOG_LINES     512
#define LOG_LINE_SIZE 200

static char ring[LOG_LINES][LOG_LINE_SIZE];
static unsigned head, count, dropped;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t ready = PTHREAD_COND_INITIALIZER;

void log_line(const char *fmt, ...)
{
	va_list ap;

	pthread_mutex_lock(&lock); /* held for a copy only, never for I/O */
	if (count == LOG_LINES) {
		dropped++;
	} else {
		va_start(ap, fmt);
		vsnprintf(ring[(head + count) % LOG_LINES], LOG_LINE_SIZE, fmt, ap);
		va_end(ap);
		count++;
		pthread_cond_signal(&ready);
	}
	pthread_mutex_unlock(&lock);
}

/* Takes one line (or the drop notice) out of the queue; lock held. */
static int take(char out[LOG_LINE_SIZE])
{
	if (dropped) {
		snprintf(out, LOG_LINE_SIZE, "(%u event lines dropped: output too slow)", dropped);
		dropped = 0;
		return 1;
	}
	if (!count) {
		return 0;
	}
	snprintf(out, LOG_LINE_SIZE, "%s", ring[head]);
	head = (head + 1) % LOG_LINES;
	count--;
	return 1;
}

static void write_line(const char *text)
{
	/* stdout's own lock: the report thread holds it across its whole summary */
	flockfile(stdout);
	fputs(text, stdout);
	fputc('\n', stdout);
	funlockfile(stdout);
}

static void *log_thread(void *arg)
{
	char text[LOG_LINE_SIZE];

	(void)arg;
	for (;;) {
		pthread_mutex_lock(&lock);
		while (!take(text)) {
			pthread_cond_wait(&ready, &lock);
		}
		pthread_mutex_unlock(&lock);
		write_line(text);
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
	char text[LOG_LINE_SIZE];

	for (;;) {
		pthread_mutex_lock(&lock);
		int got = take(text);

		pthread_mutex_unlock(&lock);
		if (!got) {
			break;
		}
		write_line(text);
	}
	fflush(stdout);
}
