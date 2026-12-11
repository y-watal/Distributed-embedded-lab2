# Host tests for the shared code and N3's speed controller:  make -C tests
CC ?= gcc
CFLAGS ?= -std=c11 -O1 -g -Wall -Wextra
CFLAGS += -I../shared
OUT ?= build

TESTS = raft_agent raft_wire raft_transport raft_route timesync blink_phase raft_random \
	raft_random_n2 raft_random_n3 speed_pid current_math elapsed overload direction

all: $(addprefix $(OUT)/,$(TESTS))
	@for t in $(TESTS); do ./$(OUT)/$$t > /dev/null && echo "PASS $$t" || { echo "FAIL $$t"; exit 1; }; done

$(OUT):
	mkdir -p $@

$(OUT)/raft_agent: raft_agent_test.c ../shared/raft_agent.c ../shared/*.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ raft_agent_test.c ../shared/raft_agent.c
$(OUT)/raft_transport: raft_transport_test.c ../shared/raft_transport.c ../shared/*.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ raft_transport_test.c ../shared/raft_transport.c
$(OUT)/timesync: timesync_test.c ../shared/timesync.c ../shared/*.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ timesync_test.c ../shared/timesync.c
$(OUT)/speed_pid: speed_pid_test.c ../node3_rear/src/speed_pid.h | $(OUT)
	$(CC) $(CFLAGS) -I../node3_rear/src -o $@ speed_pid_test.c -lm
$(OUT)/overload: overload_test.c ../shared/overload.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ overload_test.c

$(OUT)/direction: direction_test.c ../node3_rear/src/direction.h | $(OUT)
	$(CC) $(CFLAGS) -I../node3_rear/src -o $@ direction_test.c
# Random-leader mode with the seed that makes the cockpit win.
$(OUT)/raft_random: raft_random_test.c ../shared/raft_agent.c ../shared/*.h | $(OUT)
	$(CC) $(CFLAGS) -DRAFT_DEFAULT_LEADER=-1 -DRAFT_ELECTION_SEED=RAFT_SEED_PI_WINS \
		-o $@ raft_random_test.c ../shared/raft_agent.c
$(OUT)/raft_random_n2: raft_random_test.c ../shared/raft_agent.c ../shared/*.h | $(OUT)
	$(CC) $(CFLAGS) -DRAFT_DEFAULT_LEADER=-1 -DRAFT_ELECTION_SEED=RAFT_SEED_N2_WINS \
		-o $@ raft_random_test.c ../shared/raft_agent.c
$(OUT)/raft_random_n3: raft_random_test.c ../shared/raft_agent.c ../shared/*.h | $(OUT)
	$(CC) $(CFLAGS) -DRAFT_DEFAULT_LEADER=-1 -DRAFT_ELECTION_SEED=RAFT_SEED_N3_WINS \
		-o $@ raft_random_test.c ../shared/raft_agent.c
$(OUT)/%: %_test.c ../shared/*.h | $(OUT)
	$(CC) $(CFLAGS) -o $@ $<

clean:
	rm -rf $(OUT)

.PHONY: all clean
