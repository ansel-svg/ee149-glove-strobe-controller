# laptop tests for the glove logic, no esp32 needed. run with: make test
CC ?= cc
CFLAGS := -Wall -Wextra -std=gnu11

GLOVE := ../src
RECV  := ../../receiver
BUILD := build
# reuses the receiver's tiny test helper and its fake esp-now/queue functions
INCS  := -I$(GLOVE) -I$(RECV)/test

GLOVE_SRC := $(GLOVE)/imu.c $(GLOVE)/flex.c $(GLOVE)/radio.c

TESTS := imu_math packet glove_to_receiver

.PHONY: test clean

test: $(addprefix $(BUILD)/,$(TESTS))
	@status=0; \
	for t in $(TESTS); do \
	  ./$(BUILD)/$$t > $(BUILD)/$$t.log; rc=$$?; \
	  grep -E '^(FAIL|RESULT)' $(BUILD)/$$t.log | sed "s/^/$$t: /"; \
	  [ $$rc -eq 0 ] || status=1; \
	done; \
	exit $$status

$(BUILD)/imu_math: imu_math_test.c $(GLOVE_SRC)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(INCS) -o $@ $^ -lm

$(BUILD)/packet: packet_test.c $(GLOVE_SRC)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(INCS) -o $@ $^ -lm

# builds the glove code together with the receiver's real packet intake code
$(BUILD)/glove_to_receiver: glove_to_receiver_test.c $(GLOVE_SRC) $(RECV)/espnow_link.c $(RECV)/test/stubs/stub_impl.c
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(INCS) -I$(RECV) -I$(RECV)/test/stubs -o $@ $^ -lm

clean:
	rm -rf $(BUILD)
