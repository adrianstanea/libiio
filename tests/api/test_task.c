/* SPDX-License-Identifier: MIT */
/*
 * libiio - Library for interfacing industrial I/O (IIO) devices
 *
 * Copyright (C) 2026 Analog Devices, Inc.
 *
 * A task token that is enqueued again before its previous run has ended.
 * iio_task_cancel_sync() must not return while the token is still in use,
 * because the caller frees the token after that.
 */

#include <iio/iio-lock.h>
#include <iio/iio.h>
#include <stdbool.h>
#include <stddef.h>

#include "test_framework.h"

/* Long enough for a wrong iio_task_cancel_sync() to return first */
#define RUN_MS 200

struct ctx {
	struct iio_mutex *lock;
	struct iio_cond *cond;
	struct iio_task_token *token;
	/* The run of the task during which the token is cancelled */
	int cancel_run;
	int started, ended, enqueue_err;
};

static int run(void *priv, void *elm)
{
	struct ctx *c = priv;
	int nb;

	(void)elm;

	iio_mutex_lock(c->lock);
	nb = ++c->started;

	/* Stands for another thread that enqueues the token at this moment */
	if (nb == 1)
		c->enqueue_err = iio_task_token_enqueue(c->token);

	iio_cond_signal(c->cond);

	/* The condition is not signaled again: sleep for RUN_MS */
	if (nb == c->cancel_run)
		iio_cond_wait(c->cond, c->lock, RUN_MS);

	c->ended++;
	iio_mutex_unlock(c->lock);

	return 0;
}

static void cancel_during_run(int cancel_run)
{
	struct ctx c = { .cancel_run = cancel_run };
	struct iio_task *task;
	int err, started, ended;

	c.lock = iio_mutex_create();
	c.cond = iio_cond_create();
	task = iio_task_create(run, &c, "test-task");
	c.token = iio_task_token_create(task, NULL);

	iio_mutex_lock(c.lock);
	err = iio_task_token_enqueue(c.token);
	iio_task_start(task);
	while (c.started < cancel_run)
		iio_cond_wait(c.cond, c.lock, -1);
	iio_mutex_unlock(c.lock);

	iio_task_cancel_sync(c.token, -1);

	iio_mutex_lock(c.lock);
	started = c.started;
	ended = c.ended;
	iio_mutex_unlock(c.lock);

	TEST_ASSERT_EQ(err, 0, "The token should be enqueued");
	TEST_ASSERT_EQ(c.enqueue_err, 0, "The token should be enqueued again");
	TEST_ASSERT_EQ(started, cancel_run, "No other run should start");
	TEST_ASSERT_EQ(ended, cancel_run, "The run should have ended");

	iio_task_destroy(task);
	iio_task_token_destroy(c.token);
	iio_cond_destroy(c.cond);
	iio_mutex_destroy(c.lock);
}

TEST_FUNCTION(cancel_before_second_run)
{
	cancel_during_run(1);
}

TEST_FUNCTION(cancel_during_second_run)
{
	cancel_during_run(2);
}

int main(void)
{
	RUN_TEST(cancel_before_second_run);
	RUN_TEST(cancel_during_second_run);

	TEST_SUMMARY();
	return 0;
}
