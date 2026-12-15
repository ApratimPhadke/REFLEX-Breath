.PHONY: all qnx test
CFLAGS_HOST=-D_POSIX_C_SOURCE=200809L -std=c11 -O2 -Wall -Wextra -Werror
all: build/breath-host
build:
	mkdir -p build
build/breath-host: src/monitor.c | build
	$(CC) $(CFLAGS_HOST) $< -lm -o $@
qnx: | build
	qcc -Vgcc_ntoaarch64le -std=gnu11 -O2 -Wall -Wextra src/monitor.c -lm -o build/breath-pi
test: all
	$(CC) $(CFLAGS_HOST) tests/test_breath.c -lm -o build/test-breath
	build/test-breath
	python3 -m unittest discover -s tests -v
