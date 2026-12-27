/* SPDX-License-Identifier: MIT */
/*
 * libiio - Library for interfacing industrial I/O (IIO) devices
 *
 * Copyright (C) 2026 Analog Devices, Inc.
 *
 * Responses that arrive during or after the timeout of a request. The server
 * is a minimal IIOD on localhost that can delay one response. Some of the
 * errors are only seen by AddressSanitizer.
 */

#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <iio/iio.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "iiod-responder.h"
#include "test_framework.h"

#define TIMEOUT_MS 200
#define LATE_MS (TIMEOUT_MS * 3 / 2)
#define BLOCK_SIZE 4096
/* A test that takes longer than this hangs */
#define WATCHDOG_S 30

static const char xml[] = "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
			  "<context name=\"late\" version-major=\"1\" version-minor=\"0\" "
			  "version-git=\"test\" description=\"late\">"
			  "<device id=\"iio:device0\" name=\"late\">"
			  "<attribute name=\"first\" /><attribute name=\"second\" />"
			  "<buffer index=\"0\"></buffer>"
			  "<channel id=\"voltage0\" type=\"input\">"
			  "<scan-element index=\"0\" format=\"le:s16/16&gt;&gt;0\" />"
			  "</channel></device></context>";

/* What to do with the next response to <op>. Zero <op>: nothing. */
static struct {
	pthread_mutex_t lock;
	uint8_t op;
	unsigned int delay_ms; /* Wait before the response */
	unsigned int pause_ms; /* Wait in the middle of the payload */
	bool xml_is_slow;      /* Send the XML byte by byte */
} late = { .lock = PTHREAD_MUTEX_INITIALIZER };

static char uri[64];

static void sleep_ms(unsigned int ms)
{
	struct timespec ts = { .tv_sec = ms / 1000, .tv_nsec = (ms % 1000) * 1000000l };

	while (nanosleep(&ts, &ts) && errno == EINTR)
		;
}

static void set_late(uint8_t op, unsigned int delay_ms, unsigned int pause_ms)
{
	pthread_mutex_lock(&late.lock);
	late.op = op;
	late.delay_ms = delay_ms;
	late.pause_ms = pause_ms;
	pthread_mutex_unlock(&late.lock);
}

static void set_xml_is_slow(bool slow)
{
	pthread_mutex_lock(&late.lock);
	late.xml_is_slow = slow;
	pthread_mutex_unlock(&late.lock);
}

static bool xml_is_slow(void)
{
	bool slow;

	pthread_mutex_lock(&late.lock);
	slow = late.xml_is_slow;
	pthread_mutex_unlock(&late.lock);

	return slow;
}

static bool recv_all(int fd, void *dst, size_t len)
{
	return !len || recv(fd, dst, len, MSG_WAITALL) == (ssize_t)len;
}

static bool send_all(int fd, const void *src, size_t len)
{
	const char *ptr = src;

	while (len) {
		ssize_t ret = send(fd, ptr, len, 0);
		if (ret <= 0)
			return false;

		ptr += ret;
		len -= (size_t)ret;
	}

	return true;
}

/* Send the XML byte by byte, so that data arrives all the time */
static bool trickle_xml(int fd, struct iiod_command cmd)
{
	size_t i, len = 60000;

	cmd.op = IIOD_OP_RESPONSE;
	cmd.code = (int32_t)len;

	if (!send_all(fd, &cmd, sizeof(cmd)))
		return false;

	for (i = 0; i < len; i++)
		if (!send_all(fd, i < sizeof(xml) - 1 ? &xml[i] : " ", 1))
			return false;

	return true;
}

static bool respond(int fd, struct iiod_command cmd, int32_t code, const void *data)
{
	size_t len = data ? (size_t)code : 0, half = 0;
	unsigned int delay_ms = 0, pause_ms = 0;

	pthread_mutex_lock(&late.lock);
	if (late.op && late.op == cmd.op) {
		delay_ms = late.delay_ms;
		pause_ms = late.pause_ms;
		late.op = 0;
	}
	pthread_mutex_unlock(&late.lock);

	cmd.op = IIOD_OP_RESPONSE;
	cmd.code = code;

	if (delay_ms)
		sleep_ms(delay_ms);
	if (!send_all(fd, &cmd, sizeof(cmd)))
		return false;

	if (pause_ms) {
		half = len / 2;
		if (!send_all(fd, data, half))
			return false;
		sleep_ms(pause_ms);
	}

	return send_all(fd, (const char *)data + half, len - half);
}

static void *serve(void *d)
{
	static const char *const values[] = { "first", "second" };
	static const char format[] = "le:s16/16>>0";
	int fd = (int)(intptr_t)d;
	char block[BLOCK_SIZE], hello[8];
	struct iiod_command cmd;
	uint32_t mask, value = 0x01010101;
	uint8_t nb_transfers = 0;
	uint8_t event[16];
	uint64_t arg;
	bool ok;

	memset(event, 1, sizeof(event));

	ok = recv_all(fd, hello, sizeof(hello)) && send_all(fd, "0\r\n", 3);

	while (ok && recv_all(fd, &cmd, sizeof(cmd))) {
		switch (cmd.op) {
		case IIOD_OP_PRINT:
			if (xml_is_slow())
				ok = trickle_xml(fd, cmd);
			else
				ok = respond(fd, cmd, sizeof(xml) - 1, xml);
			break;
		case IIOD_OP_READ_ATTR: {
			const char *str = values[(cmd.code >> 16) & 1];

			ok = respond(fd, cmd, (int32_t)strlen(str) + 1, str);
			break;
		}
		case IIOD_OP_REFRESH_FORMAT:
			ok = respond(fd, cmd, sizeof(format), format);
			break;
		case IIOD_OP_REG_READ:
			ok = respond(fd, cmd, sizeof(value), &value);
			break;
		case IIOD_OP_OPEN_BUFFER:
			ok = recv_all(fd, &mask, sizeof(mask)) &&
			     respond(fd, cmd, sizeof(mask), &mask);
			break;
		case IIOD_OP_CREATE_BLOCK:
			ok = recv_all(fd, &arg, sizeof(arg)) && respond(fd, cmd, 0, NULL);
			break;
		case IIOD_OP_TRANSFER_BLOCK:
			memset(block, ++nb_transfers, sizeof(block));
			ok = recv_all(fd, &arg, sizeof(arg)) &&
			     respond(fd, cmd, sizeof(block), block);
			break;
		case IIOD_OP_RETRY_DEQUEUE_BLOCK:
			/* IIOD answers with an error, as the block was dequeued.
			 * Let the client enqueue the block again before that. */
			sleep_ms(TIMEOUT_MS / 4);
			ok = respond(fd, cmd, -EPERM, NULL);
			break;
		case IIOD_OP_READ_EVENT:
			ok = respond(fd, cmd, sizeof(event), event);
			break;
		default:
			ok = respond(fd, cmd, 0, NULL);
			break;
		}
	}

	close(fd);
	return NULL;
}

static void *accept_clients(void *d)
{
	int fd, one = 1, listen_fd = (int)(intptr_t)d;
	pthread_t thd;

	while ((fd = accept(listen_fd, NULL, NULL)) >= 0) {
		setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

		if (pthread_create(&thd, NULL, serve, (void *)(intptr_t)fd))
			close(fd);
		else
			pthread_detach(thd);
	}

	return NULL;
}

static bool start_server(void)
{
	struct sockaddr_in addr = { .sin_family = AF_INET };
	socklen_t len = sizeof(addr);
	pthread_t thd;
	int fd;

	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

	fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0 || bind(fd, (struct sockaddr *)&addr, sizeof(addr)) || listen(fd, 8) ||
			getsockname(fd, (struct sockaddr *)&addr, &len))
		return false;

	snprintf(uri, sizeof(uri), "ip:127.0.0.1:%u", (unsigned int)ntohs(addr.sin_port));

	if (pthread_create(&thd, NULL, accept_clients, (void *)(intptr_t)fd))
		return false;

	pthread_detach(thd);
	return true;
}

static struct iio_context *open_context(void)
{
	struct iio_context *ctx = iio_create_context(NULL, uri);

	if (iio_err(ctx) || iio_context_set_timeout(ctx, TIMEOUT_MS)) {
		fprintf(stderr, "Unable to connect to the test server\n");
		exit(EXIT_FAILURE);
	}

	return ctx;
}

static ssize_t read_attr(struct iio_context *ctx, const char *name, char *dst, size_t len)
{
	struct iio_device *dev = iio_context_get_device(ctx, 0);

	return iio_attr_read_raw(iio_device_find_attr(dev, name), dst, len);
}

static bool all_bytes_are(const void *data, size_t len, char value)
{
	const char *ptr = data;
	size_t i;

	for (i = 0; i < len; i++)
		if (ptr[i] != value)
			return false;

	return true;
}

/* A buffer with one block, on a connection of its own */
struct capture {
	struct iio_channels_mask *mask;
	struct iio_buffer_stream *stream;
	struct iio_block *block;
};

static struct capture start_capture(struct iio_context *ctx)
{
	struct iio_device *dev = iio_context_get_device(ctx, 0);
	struct capture cap;

	cap.mask = iio_create_channels_mask(1);
	iio_channel_enable(iio_device_get_channel(dev, 0), cap.mask);

	cap.stream = iio_buffer_open(iio_device_get_buffer(dev, 0), cap.mask);
	if (iio_err(cap.stream)) {
		fprintf(stderr, "Unable to open the buffer\n");
		exit(EXIT_FAILURE);
	}

	cap.block = iio_buffer_stream_create_block(cap.stream, BLOCK_SIZE);
	if (iio_err(cap.block) || iio_buffer_stream_start(cap.stream)) {
		fprintf(stderr, "Unable to start the capture\n");
		exit(EXIT_FAILURE);
	}

	return cap;
}

static void stop_capture(struct capture *cap)
{
	iio_buffer_stream_cancel(cap->stream);
	if (cap->block)
		iio_block_destroy(cap->block);
	iio_buffer_close(cap->stream);
	iio_channels_mask_destroy(cap->mask);
}

TEST_FUNCTION(attr_is_not_written_after_timeout)
{
	struct iio_context *ctx = open_context();
	char buf[16];
	ssize_t ret;

	set_late(IIOD_OP_READ_ATTR, 0, LATE_MS);
	ret = read_attr(ctx, "first", buf, sizeof(buf));
	TEST_ASSERT_EQ(ret, -ETIMEDOUT, "Reading the attribute times out");

	memset(buf, '.', sizeof(buf));
	sleep_ms(LATE_MS);
	TEST_ASSERT(all_bytes_are(buf, sizeof(buf), '.'),
			"The late value is not written to the caller's buffer");

	iio_context_destroy(ctx);
}

TEST_FUNCTION(register_is_not_written_after_timeout)
{
	struct iio_context *ctx = open_context();
	struct iio_device *dev = iio_context_get_device(ctx, 0);
	uint32_t value;
	int ret;

	set_late(IIOD_OP_REG_READ, 0, LATE_MS);
	ret = iio_device_reg_read(dev, 0, &value);
	TEST_ASSERT_EQ(ret, -ETIMEDOUT, "Reading the register times out");

	memset(&value, 0, sizeof(value));
	sleep_ms(LATE_MS);
	TEST_ASSERT(all_bytes_are(&value, sizeof(value), 0),
			"The late value is not written to the caller's variable");

	iio_context_destroy(ctx);
}

TEST_FUNCTION(opening_times_out_while_xml_arrives)
{
	const struct iio_context_params params = { .timeout_ms = 10 };
	struct iio_context *ctx;
	unsigned int i, nb_opened = 0;

	set_xml_is_slow(true);

	/* The data must arrive between the timeout and the end of the
	 * connection, which takes several tries. */
	for (i = 0; i < 100; i++) {
		ctx = iio_create_context(&params, uri);
		if (!iio_err(ctx)) {
			nb_opened++;
			iio_context_destroy(ctx);
		}
	}

	set_xml_is_slow(false);

	TEST_ASSERT_EQ(nb_opened, 0, "Opening the context times out");
}

TEST_FUNCTION(block_is_freed_while_data_arrives)
{
	struct iio_context *ctx = open_context();
	struct capture cap = start_capture(ctx);
	char buf[16];
	ssize_t ret;

	set_late(IIOD_OP_TRANSFER_BLOCK, 0, LATE_MS);
	ret = iio_block_enqueue(cap.block, 0, false);
	TEST_ASSERT_EQ(ret, 0, "Block is enqueued");

	/* Half of the data is there. */
	sleep_ms(TIMEOUT_MS / 2);
	iio_block_destroy(cap.block);
	cap.block = NULL;
	sleep_ms(LATE_MS);

	ret = read_attr(ctx, "second", buf, sizeof(buf));
	TEST_ASSERT(ret > 0, "The connection still works");

	stop_capture(&cap);
	iio_context_destroy(ctx);
}

TEST_FUNCTION(event_stream_is_closed_while_event_arrives)
{
	struct iio_context *ctx = open_context();
	struct iio_event_stream *stream;

	set_late(IIOD_OP_READ_EVENT, 0, LATE_MS);
	stream = iio_device_create_event_stream(iio_context_get_device(ctx, 0));
	TEST_ASSERT(!iio_err(stream), "Event stream is created");

	if (!iio_err(stream)) {
		sleep_ms(TIMEOUT_MS / 4);
		iio_event_stream_destroy(stream);
	}

	sleep_ms(LATE_MS);
	iio_context_destroy(ctx);
}

static void check_block_after_timeout(unsigned int delay_ms, unsigned int pause_ms)
{
	struct iio_context *ctx = open_context();
	struct capture cap = start_capture(ctx);
	unsigned int i;
	int ret;

	set_late(IIOD_OP_TRANSFER_BLOCK, delay_ms, pause_ms);
	ret = iio_block_enqueue(cap.block, 0, false);
	TEST_ASSERT_EQ(ret, 0, "Block is enqueued");
	ret = iio_block_dequeue(cap.block, false);
	TEST_ASSERT_EQ(ret, -ETIMEDOUT, "The first wait times out");

	/* The late data belongs to the first transfer, and the response to each
	 * later one must not be mistaken for that of another. */
	for (i = 1; i <= 4; i++) {
		ret = iio_block_dequeue(cap.block, false);
		TEST_ASSERT_EQ(ret, 0, "Block is dequeued");
		TEST_ASSERT(all_bytes_are(iio_block_start(cap.block), BLOCK_SIZE, (char)i),
				"The block has the data of its transfer");
		ret = iio_block_enqueue(cap.block, 0, false);
		TEST_ASSERT_EQ(ret, 0, "Block is enqueued again");
	}

	stop_capture(&cap);
	iio_context_destroy(ctx);
}

TEST_FUNCTION(block_response_starts_after_timeout)
{
	check_block_after_timeout(LATE_MS, 0);
}

TEST_FUNCTION(block_response_ends_after_timeout)
{
	check_block_after_timeout(0, LATE_MS);
}

/* With a deep queue, a block can wait for longer than the timeout before
 * its turn comes. The timeout must count from the dequeue. */
TEST_FUNCTION(block_timeout_starts_with_the_dequeue)
{
	struct iio_context *ctx = open_context();
	struct capture cap = start_capture(ctx);
	int ret;

	set_late(IIOD_OP_TRANSFER_BLOCK, TIMEOUT_MS * 2, 0);
	ret = iio_block_enqueue(cap.block, 0, false);
	TEST_ASSERT_EQ(ret, 0, "The block should be enqueued");

	sleep_ms(LATE_MS);
	ret = iio_block_dequeue(cap.block, false);
	TEST_ASSERT_EQ(ret, 0, "The dequeue should wait for its own timeout");

	stop_capture(&cap);
	iio_context_destroy(ctx);
}

TEST_FUNCTION(late_response_is_not_taken_for_the_next_one)
{
	struct iio_context *ctx = open_context();
	unsigned int i;
	char buf[16];
	ssize_t ret;

	/* The response comes while the next request waits. */
	set_late(IIOD_OP_READ_ATTR, LATE_MS, 0);
	ret = read_attr(ctx, "first", buf, sizeof(buf));
	TEST_ASSERT_EQ(ret, -ETIMEDOUT, "Reading the attribute times out");

	for (i = 0; i < 3; i++) {
		ret = read_attr(ctx, "second", buf, sizeof(buf));
		TEST_ASSERT(ret > 0 && !strcmp(buf, "second"), "Second attribute is correct");
		ret = read_attr(ctx, "first", buf, sizeof(buf));
		TEST_ASSERT(ret > 0 && !strcmp(buf, "first"), "First attribute is correct");
	}

	/* The next request times out as well. */
	set_late(IIOD_OP_READ_ATTR, TIMEOUT_MS * 5 / 2, 0);
	ret = read_attr(ctx, "first", buf, sizeof(buf));
	TEST_ASSERT_EQ(ret, -ETIMEDOUT, "Reading the first attribute times out");
	ret = read_attr(ctx, "first", buf, sizeof(buf));
	TEST_ASSERT_EQ(ret, -ETIMEDOUT, "Reading it again times out");
	ret = read_attr(ctx, "second", buf, sizeof(buf));
	TEST_ASSERT(ret > 0 && !strcmp(buf, "second"), "Second attribute is correct");

	iio_context_destroy(ctx);
}

int main(void)
{
	DEBUG_PRINT("=== libiio Late Responses Tests ===\n\n");

	signal(SIGPIPE, SIG_IGN);
	alarm(WATCHDOG_S);

	if (!start_server()) {
		fprintf(stderr, "Unable to start the test server\n");
		return EXIT_FAILURE;
	}

	RUN_TEST(attr_is_not_written_after_timeout);
	RUN_TEST(register_is_not_written_after_timeout);
	RUN_TEST(opening_times_out_while_xml_arrives);
	RUN_TEST(block_is_freed_while_data_arrives);
	RUN_TEST(event_stream_is_closed_while_event_arrives);
	RUN_TEST(block_response_starts_after_timeout);
	RUN_TEST(block_response_ends_after_timeout);
	RUN_TEST(block_timeout_starts_with_the_dequeue);
	RUN_TEST(late_response_is_not_taken_for_the_next_one);

	TEST_SUMMARY();
	return 0;
}
